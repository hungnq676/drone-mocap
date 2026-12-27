"""Do fps that cua cam UVC o MJPG 1280x720 va do deu giua cac khung.

Chay: ~/miniconda3/envs/mocap/bin/python fps_bench.py [/dev/video0] [exposure x100us]
- "chi lay JPEG": cam + USB gui duoc bao nhieu (khong giai nen)
- "lay + giai nen": giong cam_web_uvc.py dang lam
dt = khoang cach giua 2 khung; khung 150 fps chuan la 6.67 ms, dt ~13 ms nghia la mat 1 khung.
"""
import subprocess
import sys
import time

import cv2 as cv
import numpy as np

dev = sys.argv[1] if len(sys.argv) > 1 else "/dev/video0"
exp = sys.argv[2] if len(sys.argv) > 2 else "1"
subprocess.run(["v4l2-ctl", "-d", dev, "-c", f"auto_exposure=1,exposure_time_absolute={exp},gain=1"])


def run(fps, decode, secs=4):
    cap = cv.VideoCapture(dev, cv.CAP_V4L2)
    cap.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv.CAP_PROP_FRAME_HEIGHT, 720)
    cap.set(cv.CAP_PROP_FPS, fps)
    cap.set(cv.CAP_PROP_CONVERT_RGB, 1 if decode else 0)
    for _ in range(30):
        cap.read()
    ts, sizes, t0 = [], [], time.time()
    while time.time() - t0 < secs:
        ok, buf = cap.read()
        if ok:
            ts.append(cap.get(cv.CAP_PROP_POS_MSEC))  # thoi diem driver nhan khung
            if not decode:
                sizes.append(buf.size)
    cap.release()
    dt = np.diff(ts)
    dt = dt[dt > 0]
    nominal = 1000 / fps
    lost = int(np.sum(np.round(dt / nominal) - 1))
    name = "lay + giai nen" if decode else "chi lay JPEG  "
    line = (f"{fps} fps {name}: {len(ts) / secs:6.1f} fps | dt tb {dt.mean():5.2f} ms, "
            f"min {dt.min():5.2f}, max {dt.max():6.2f}, mat ~{lost} khung / {secs}s")
    if sizes:
        kb = np.mean(sizes) / 1024
        line += f" | JPEG {kb:.0f} KB ({kb * len(ts) / secs / 1024:.1f} MB/s)"
    print(line)


for fps in (120, 150):
    run(fps, decode=False)
    run(fps, decode=True)
