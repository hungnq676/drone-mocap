# Bring the dots of free-running (unsynchronised, rolling shutter) cameras to one common instant.
#
# Each frame has the driver timestamp ts (CLOCK_MONOTONIC, shared by all cameras). The true time of a dot is
#     t = ts + offset[camera] + readout * y / H
# offset: fixed per-camera difference between the timestamp and the real exposure (USB, encoder, driver)
# readout: rolling shutter, time from the first to the last sensor row (y = raw image row of the dot)
# A dot is followed from one frame to the next by its nearest neighbour and its position is interpolated
# linearly to the requested time. offset and readout are estimated by sync_calib.py.
import json
import os

import numpy as np

H = 1080
MATCH_PX = 60.0      # max raw-pixel jump of a dot between two frames (1 m/s at 2 m is ~7 px per frame)
MAX_EXTRAP = 0.5     # extrapolate at most half a frame past the newest frame
SYNC_FILE = os.path.expanduser("~/RL/mocap/cam_settings/obsbot_sync.json")


def load(names):
    try:
        d = json.load(open(SYNC_FILE))
        return [float(d["offset_s"].get(n, 0.0)) for n in names], float(d.get("readout_s", 0.0))
    except (FileNotFoundError, KeyError, json.JSONDecodeError):
        return [0.0] * len(names), 0.0


def frame_mid(frame, offset, readout):
    return frame[0] + offset + readout / 2


def interpolate(frames, t_ref, offset, readout):
    # frames: [(ts, undistorted dots [[u, v]], raw dots [[x, y]]), ...] oldest first
    # returns undistorted dots at t_ref
    if not frames:
        return []
    if len(frames) == 1:
        return [list(p) for p in frames[0][1]]
    k = next((i for i, f in enumerate(frames) if frame_mid(f, offset, readout) >= t_ref), None)
    if k is None:
        k = len(frames) - 1                   # all frames older than t_ref: extrapolate from the last two
    k = max(k, 1)
    f0, f1 = frames[k - 1], frames[k]
    out = []
    raw0 = np.asarray(f0[2], float).reshape(-1, 2)
    for (u1, v1), (x1, y1) in zip(f1[1], f1[2]):
        if len(raw0) == 0:
            out.append([u1, v1])
            continue
        d = np.hypot(raw0[:, 0] - x1, raw0[:, 1] - y1)
        j = int(np.argmin(d))
        if d[j] > MATCH_PX:
            out.append([u1, v1])               # new dot, nothing to interpolate from
            continue
        t0 = f0[0] + offset + readout * raw0[j, 1] / H
        t1 = f1[0] + offset + readout * y1 / H
        if t1 - t0 < 1e-4:
            out.append([u1, v1])
            continue
        a = min(max((t_ref - t0) / (t1 - t0), -MAX_EXTRAP), 1 + MAX_EXTRAP)
        u0, v0 = f0[1][j]
        out.append([u0 + a * (u1 - u0), v0 + a * (v1 - v0)])
    return out
