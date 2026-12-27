# Estimate the per-camera time offset and the rolling shutter readout time from one LED moved fast.
#
#   python sync_calib.py record 40          # index.py must be stopped; wave the LED quickly for 40 s
#   python sync_calib.py solve sync_rec/rec_<date>.json   (checks the recording first; --force to skip)
#
# With the camera poses already calibrated, the LED is triangulated at the times of the first camera's frames
# with the other cameras' dots interpolated to those times (frame_sync.interpolate). Wrong offsets or a wrong
# readout put the interpolated dots at the wrong place on the LED's path, so the reprojection error grows with
# the LED speed. The offsets and readout that minimise it are written to cam_settings/obsbot_sync.json.
import json
import os
import sys
import time

import numpy as np
from scipy.optimize import minimize

import frame_sync

HERE = os.path.dirname(os.path.abspath(__file__))


def load_geometry():
    st = json.load(open(os.path.join(HERE, "mocap-state.json")))
    intr = json.load(open(os.path.expanduser("~/RL/mocap/cam_settings/obsbot_intrinsics.json")))
    names = sorted(intr)
    Ps = [np.asarray(intr[n]["intrinsic_matrix"]) @ np.c_[np.asarray(p["R"]), np.ravel(p["t"])]
          for n, p in zip(names, st["camera_poses"])]
    return names, Ps


def record(seconds):
    from uvc_cams import UVCCameras
    cams = UVCCameras()
    time.sleep(4)  # let the exposure settle
    cams.record = []
    print(f"recording {seconds} s: move the LED FAST (1-2 m/s), up and down too, seen by all cameras")
    t0 = time.time()
    while time.time() - t0 < seconds:
        time.sleep(5)
        print(f"  {time.time() - t0:.0f} s, {len(cams.record)} frames", flush=True)
    rec = [(i, ts, dots[:1], raw[:1]) for i, ts, dots, raw in cams.record]  # one LED: biggest dot only
    cams.close()
    if not rec:
        sys.exit("no frames: is index.py (or another camera program) still running?")
    os.makedirs(os.path.join(HERE, "sync_rec"), exist_ok=True)
    path = os.path.join(HERE, "sync_rec", time.strftime("rec_%Y%m%d_%H%M%S.json"))
    json.dump({"names": cams.names, "frames": rec}, open(path, "w"))
    print("saved", path)
    check(rec, cams.names)
    os._exit(0)


def check(rec, names):
    # is the recording usable? every camera must see the LED often and the LED must move fast enough
    _, Ps = load_geometry()
    frames = split(rec, len(names))
    seen = [sum(1 for f in fr if f[1]) / max(len(fr), 1) for fr in frames]
    # LED speed from camera A's image motion, converted roughly to m/s with ~3.5 m distance and f ~1400 px
    a = [(f[0], f[1][0]) for f in frames[0] if f[1]]
    speeds = [np.hypot(*np.subtract(q[1], p[1])) / max(q[0] - p[0], 1e-3) * 3.5 / 1400 for p, q in zip(a, a[1:])]
    fast = float(np.mean(np.array(speeds) > 0.5)) if speeds else 0.0
    print("LED seen by each camera: " + ", ".join(f"{n} {s * 100:.0f}%" for n, s in zip(names, seen))
          + f" | moving faster than ~0.5 m/s: {fast * 100:.0f}% of the time")
    ok = min(seen) > 0.6 and fast > 0.3
    if not ok:
        print("NOT GOOD ENOUGH: every camera should see the LED > 60% of the time and the LED should move fast "
              "> 30% of the time. Record again.")
    return ok


def split(rec, n_cams):
    frames = [[] for _ in range(n_cams)]
    for i, ts, dots, raw in rec:
        frames[i].append((ts, dots, raw))
    for f in frames:
        f.sort(key=lambda x: x[0])
    return frames


def triangulate(Ps, uvs):
    A = []
    for P, (u, v) in zip(Ps, uvs):
        A.append(u * P[2] - P[0])
        A.append(v * P[2] - P[1])
    X = np.linalg.svd(np.array(A))[2][-1]
    X = X[:3] / X[3]
    err = [np.hypot(*((P @ np.r_[X, 1])[:2] / (P @ np.r_[X, 1])[2] - uv)) for P, uv in zip(Ps, uvs)]
    return X, float(np.sqrt(np.mean(np.square(err))))


def cost(params, frames, Ps, refs, detail=False):
    offsets = np.r_[0.0, params[:-1]]
    readout = params[-1]
    errs, speeds = [], []
    for j in refs:  # reference = middle of the first camera's frame j, like UVCCameras.read
        t_ref = frame_sync.frame_mid(frames[0][j], offsets[0], readout)
        uvs, use = [], []
        for c, f in enumerate(frames):
            # frames around t_ref only (interpolate() walks the list)
            k = np.searchsorted(times[c], t_ref - offsets[c])
            win = [x for x in f[max(k - 3, 0):k + 3] if x[1]]
            if len(win) < 2:
                continue
            d = frame_sync.interpolate(win, t_ref, offsets[c], readout)
            if d:
                uvs.append(d[0])
                use.append(c)
        if len(use) >= 3:
            _, e = triangulate([Ps[c] for c in use], uvs)
            errs.append(min(e, 30.0))
    errs = np.array(errs)
    return (np.mean(errs), np.median(errs), len(errs)) if detail else np.mean(errs)


def solve(path):
    global times
    d = json.load(open(path))
    names, Ps = load_geometry()
    assert names == d["names"], (names, d["names"])
    if not check(d["frames"], names) and "--force" not in sys.argv:
        sys.exit("not solving (add --force to try anyway)")
    frames = split(d["frames"], len(names))
    times = [np.array([x[0] for x in f]) for f in frames]
    refs = [j for j in range(1, len(frames[0]) - 1) if frames[0][j][1]]
    refs = refs[::max(1, len(refs) // 3000)]
    print(f"{len(frames[0])} frames of camera {names[0]}, {len(refs)} used; frames per camera "
          f"{[len(f) for f in frames]}")
    x = np.zeros(len(names))  # offsets of cameras 1.. (s) and readout (s)
    print(f"no correction: mean {cost(x, frames, Ps, refs):.2f} px")
    # coarse: each offset on a 1 ms grid, then the readout, twice over
    for _ in range(2):
        for k in range(len(x)):
            grid = np.arange(0, 0.0121, 0.001) if k == len(x) - 1 else x[k] + np.arange(-0.02, 0.0201, 0.001)
            vals = [cost(np.r_[x[:k], g, x[k + 1:]], frames, Ps, refs) for g in grid]
            x[k] = grid[int(np.argmin(vals))]
        print(f"  coarse: offsets {np.round(x[:-1] * 1000, 1)} ms, readout {x[-1] * 1000:.1f} ms, "
              f"mean {cost(x, frames, Ps, refs):.2f} px")
    r = minimize(cost, x, args=(frames, Ps, refs), method="Nelder-Mead",
                 options={"xatol": 2e-5, "fatol": 1e-3, "initial_simplex": np.r_[[x], x + np.eye(len(x)) * 0.001]})
    x = r.x
    mean, med, n = cost(x, frames, Ps, refs, detail=True)
    if not np.isfinite(mean) or n < 500:
        sys.exit(f"only {n} usable points, nothing saved")
    offsets = {n_: float(o) for n_, o in zip(names, np.r_[0.0, x[:-1]])}
    print(f"result: offsets {[round(o * 1000, 2) for o in offsets.values()]} ms, readout {x[-1] * 1000:.2f} ms, "
          f"error mean {mean:.2f} px median {med:.2f} px ({n} points)")
    json.dump({"offset_s": offsets, "readout_s": float(x[-1]), "from": os.path.basename(path),
               "error_mean_px": mean, "error_median_px": med, "date": time.strftime("%Y-%m-%d %H:%M")},
              open(frame_sync.SYNC_FILE, "w"), indent=2)
    print("saved", frame_sync.SYNC_FILE, "(restart index.py to use it)")


times = None

if __name__ == "__main__":
    if sys.argv[1] == "record":
        record(float(sys.argv[2]) if len(sys.argv) > 2 else 40)
    else:
        solve(sys.argv[2])
