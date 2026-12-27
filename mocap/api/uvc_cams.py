# 4 OBSBOT Meet SE (UVC) cameras for the mocap, in place of pseyepy.
#
# Each camera runs in its own process (OpenCV releases the GIL, but the Python glue around
# 400 frames/s does not scale in threads): grab MJPG 1920x1080@100 (full frame; 720p@120/150
# is a centre crop), decode only the luma plane at full resolution to find the dots with
# sub-pixel centroids, read each dot's colour from a 1/8 colour decode, undistort the dot
# coordinates (not the image) and send them to the main process with a small preview image.
#
# Dots come out in undistorted pixel coordinates of the full 1920x1080 image, so the rest of
# the app can keep using P = K [R|t] with no distortion, exactly as it did with cv.remap.
import collections
import glob
import json
import multiprocessing as mp
import os
import re
import subprocess
import sys
import threading
import time

import cv2 as cv
import numpy as np

import frame_sync

MOCAP_DIR = os.path.expanduser("~/RL/mocap")
sys.path.insert(0, os.path.join(MOCAP_DIR, "cam_settings"))
from cam_names import NAMES  # noqa: E402

INTRINSICS = os.path.join(MOCAP_DIR, "cam_settings", "obsbot_intrinsics.json")
W, H, FPS = 1920, 1080, 100
PREVIEW_DIV = 4          # preview = 1/4 colour decode (480x270)
PREVIEW_EVERY = 4        # send a preview every 4th frame (25 Hz)
LOCKED = ("focus_automatic_continuous=0,zoom_absolute=0,pan_absolute=0,tilt_absolute=0,"
          "backlight_compensation=0,white_balance_automatic=0,sharpness=0,power_line_frequency=1")


def _v4l2(dev, ctrls):
    subprocess.run(["v4l2-ctl", "-d", dev, "-c", ctrls], check=False, capture_output=True)


def _open(link):
    dev = os.path.realpath(link)
    cap = cv.VideoCapture(dev, cv.CAP_V4L2)
    cap.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv.CAP_PROP_FRAME_HEIGHT, H)
    cap.set(cv.CAP_PROP_FPS, FPS)
    cap.set(cv.CAP_PROP_CONVERT_RGB, 0)  # raw JPEG, decoded below
    return dev, cap


def _worker(link, K, D, queue, settings):
    import obsbot_xu
    cv.setNumThreads(1)
    dev, cap = _open(link)
    K, D = np.asarray(K, np.float64), np.asarray(D, np.float64)
    seq, t_ai, applied = 0, 0.0, None
    t_ok = time.time()

    def apply_ctrls(exposure, gain):
        # manual exposure first, otherwise exposure_time_absolute is ignored (inactive in auto mode);
        # in a thread so the v4l2-ctl calls never stall the frame loop
        _v4l2(dev, LOCKED)
        _v4l2(dev, "auto_exposure=1")
        _v4l2(dev, f"exposure_time_absolute={exposure},gain={gain}")

    while True:
        want = (settings[0], settings[1], settings[2])  # exposure, gain, threshold
        try:
            ok, buf = cap.read()
        except cv.error:
            ok = False
        if not ok:
            time.sleep(0.01)
            if time.time() - t_ok > 1.5:
                # the camera dropped off the USB bus (hub reset, cable): it comes back as a new /dev/videoN
                # under the same by-path link, so reopen it and apply the controls again
                cap.release()
                while not os.path.exists(link):
                    time.sleep(0.5)
                time.sleep(1.0)
                dev, cap = _open(link)
                applied, t_ai, t_ok = None, 0.0, time.time()
                print(f"camera {link.split('usb-0:')[1].split(':')[0]}: reopened {dev}", flush=True)
            continue
        t = time.time()
        t_ok = t
        # driver timestamp of the frame (CLOCK_MONOTONIC, same clock for every camera process)
        ts = cap.get(cv.CAP_PROP_POS_MSEC) / 1000.0 or time.monotonic()
        seq += 1
        # controls are applied once the stream runs (the cam can ignore or reset them before), and again
        # every 2 s: another program (calib_uvc, the cam itself) may have switched back to auto exposure
        if want[:2] != applied or t - t_ai > 2:
            threading.Thread(target=apply_ctrls, args=want[:2], daemon=True).start()
            applied = want[:2]
        if t - t_ai > 2:  # AI auto framing can come back (hand gesture); XU writes only work while streaming
            try:
                fd = os.open(link, os.O_RDWR)
                obsbot_xu.xu(fd, 6, obsbot_xu.SET_CUR, 60, bytes([0x16, 0x02, 0x00, 0x00]))
                os.close(fd)
            except OSError:
                pass
            t_ai = t
        y = cv.imdecode(buf, cv.IMREAD_GRAYSCALE)
        if y is None:
            continue
        b = cv.threshold(y, want[2], 255, cv.THRESH_BINARY)[1]
        raw, sizes = [], []
        for c in cv.findContours(b, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_NONE)[0]:
            m = cv.moments(c)
            if m["m00"] > 0:
                raw.append((m["m10"] / m["m00"], m["m01"] / m["m00"]))
                sizes.append(m["m00"])
        # biggest blob first: the calibration step only uses the first dot of each camera,
        # and stray specks (status LEDs on equipment) are small
        order = sorted(range(len(raw)), key=lambda k: -sizes[k])
        raw, sizes = [raw[k] for k in order], [sizes[k] for k in order]
        dots, colors = [], []
        if raw:
            small = cv.imdecode(buf, cv.IMREAD_REDUCED_COLOR_8)
            for x, yy in raw:
                colors.append(small[min(int(yy / 8), small.shape[0] - 1), min(int(x / 8), small.shape[1] - 1)].tolist())
            und = cv.undistortPoints(np.array(raw, np.float64).reshape(-1, 1, 2), K, D, P=K)
            dots = np.round(und.reshape(-1, 2), 2).tolist()  # 0.01 px is plenty and keeps socket messages small
        preview = None
        if seq % PREVIEW_EVERY == 0:
            preview = cv.imdecode(buf, cv.IMREAD_REDUCED_COLOR_4)
        try:
            queue.put_nowait((seq, t, dots, raw, colors, sizes, preview, ts))
        except Exception:
            pass  # main process is behind: drop this frame rather than queue up latency


class UVCCameras:
    def __init__(self):
        params = json.load(open(INTRINSICS))
        self.cams = []  # (name, port, link)
        for p in sorted(glob.glob("/dev/v4l/by-path/*-video-index0")):
            port = re.search(r"usb-0:([\d.]+):", p).group(1)
            name = NAMES.get(port)
            if name is None or name not in params:
                print(f"cam on USB port {port}: no name / no intrinsics, skipped")
                continue
            self.cams.append((name, port, p))
        self.cams.sort()
        self.names = [c[0] for c in self.cams]
        print("cameras:", [(n, port) for n, port, _ in self.cams])
        # camera_params in the format helpers.py expects
        self.camera_params = [{"intrinsic_matrix": params[n]["intrinsic_matrix"],
                               "distortion_coef": params[n]["distortion_coef"], "rotation": 0} for n in self.names]
        # fork, not spawn: spawn re-imports the main script (index.py: serial port, Flask app) in every worker
        ctx = mp.get_context("fork")
        self.settings = ctx.Array("i", [1, 1, 40])  # exposure (x100 us), gain, luma threshold
        self.latest = [None] * len(self.cams)
        self.cond = threading.Condition()
        self.queues, self.procs = [], []
        for (name, port, link), cp in zip(self.cams, self.camera_params):
            q = ctx.Queue(maxsize=4)
            pr = ctx.Process(target=_worker, args=(link, cp["intrinsic_matrix"], cp["distortion_coef"], q, self.settings),
                             daemon=True)
            pr.start()
            self.queues.append(q)
            self.procs.append(pr)
        self.previews = [np.zeros((H // PREVIEW_DIV, W // PREVIEW_DIV, 3), np.uint8) for _ in self.cams]
        for i in range(len(self.cams)):
            threading.Thread(target=self._drain, args=(i,), daemon=True).start()
        self.last_seq0 = 0
        # recent frames per camera for the time interpolation: (ts, dots, raw)
        self.history = [collections.deque(maxlen=12) for _ in self.cams]
        self.offsets, self.readout = frame_sync.load(self.names)
        print(f"time sync: offsets {[round(o * 1000, 2) for o in self.offsets]} ms, readout {self.readout * 1000:.2f} ms")
        self.record = None  # list -> every frame is appended (sync_calib.py)

    def _drain(self, i):
        while True:
            item = self.queues[i].get()
            with self.cond:
                self.latest[i] = item
                self.history[i].append((item[7], item[2], item[3]))
                if self.record is not None:
                    self.record.append((i, item[7], item[2], item[3]))
                if item[6] is not None:
                    self.previews[i] = item[6]
                self.cond.notify_all()

    def close(self):
        # daemon workers are only killed by a normal interpreter exit; os._exit or a crash leaves them holding the cameras
        for pr in self.procs:
            pr.kill()
        for pr in self.procs:
            pr.join(timeout=2)

    def set_settings(self, exposure, gain, threshold=None):
        self.settings[0] = int(min(max(exposure, 1), 2500))
        self.settings[1] = int(min(max(gain, 1), 128))
        if threshold is not None:
            self.settings[2] = int(min(max(threshold, 1), 254))

    def read(self, timeout=0.2, previews=True):
        # the cameras run free: wait for a new frame of the first camera, then bring every camera's dots to
        # one instant, the middle of the first camera's previous frame (one frame of latency, so that the
        # other cameras already have a frame after it to interpolate towards)
        with self.cond:
            self.cond.wait_for(lambda: self.latest[0] is not None and self.latest[0][0] != self.last_seq0, timeout)
            items = list(self.latest)
            previews = [p.copy() for p in self.previews] if previews else None
            hist = [list(h) for h in self.history]
        if items[0] is not None:
            self.last_seq0 = items[0][0]
        if len(hist[0]) >= 2:
            t_ref = frame_sync.frame_mid(hist[0][-2], self.offsets[0], self.readout)
            dots = [frame_sync.interpolate(h, t_ref, o, self.readout) for h, o in zip(hist, self.offsets)]
        else:
            t_ref, dots = None, [[] if it is None else it[2] for it in items]
        raws = [[] if it is None else it[3] for it in items]
        return dots, raws, previews, t_ref
