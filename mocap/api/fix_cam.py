# Re-place one camera that moved on its mount, keeping every other camera, the scale, the floor and the origin.
#
#   python fix_cam.py record 40          # index.py running with the camera stream on, triangulation off;
#                                        # wave ONE LED (the calibration ring) slowly through the room
#   python fix_cam.py check calib_points/fixcam_<date>.json        # which camera is off, by how much
#   python fix_cam.py solve calib_points/fixcam_<date>.json C      # re-place camera C, writes mocap-state.json
#
# The LED is triangulated by the other cameras with their current poses; the moved camera is placed against
# those 3D points with solvePnP. Camera A defines the coordinate frame and cannot be re-placed this way.
import json
import os
import sys
import time

import cv2 as cv
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
STATE = os.path.join(HERE, "mocap-state.json")
INTRINSICS = os.path.expanduser("~/RL/mocap/cam_settings/obsbot_intrinsics.json")


def record(seconds):
    import socketio
    sio, frames = socketio.Client(), []
    sio.on("image-points", lambda d: frames.append(d))
    sio.connect("http://localhost:3001", transports=["polling"])
    sio.emit("capture-points", {"startOrStop": "start"})
    print(f"recording {seconds:.0f} s: wave one LED slowly everywhere the cameras see (high, low, corners)", flush=True)
    t0 = time.time()
    while time.time() - t0 < seconds:
        time.sleep(5)
        print(f"  {time.time() - t0:.0f} s, {len(frames)} frames", flush=True)
    sio.emit("capture-points", {"startOrStop": "stop"})
    time.sleep(0.5)
    sio.disconnect()
    if not frames:
        sys.exit("no frames: is the camera stream on (web page) and triangulation off?")
    os.makedirs(os.path.join(HERE, "calib_points"), exist_ok=True)
    path = os.path.join(HERE, "calib_points", time.strftime("fixcam_%Y%m%d_%H%M%S.json"))
    json.dump(frames, open(path, "w"))
    print("saved", path)
    check(path)


def load(path):
    st = json.load(open(STATE))
    intr = json.load(open(INTRINSICS))
    names = sorted(intr)
    Ks = [np.asarray(intr[n]["intrinsic_matrix"], float) for n in names]
    poses = [(np.asarray(p["R"], float), np.ravel(p["t"]).astype(float)) for p in st["camera_poses"]]
    pts = np.array([[[np.nan, np.nan] if q is None or q[0] is None else q for q in f] for f in json.load(open(path))], float)
    return st, names, Ks, poses, pts


def triangulate(Ps, uvs):
    A = []
    for P, (u, v) in zip(Ps, uvs):
        A += [u * P[2] - P[0], v * P[2] - P[1]]
    X = np.linalg.svd(np.array(A))[2][-1]
    return X[:3] / X[3]


def project(K, R, t, X):
    h = K @ (R @ X + t)
    return h[:2] / h[2]


def points_without(c, Ks, poses, pts, max_px=3.0):
    # LED positions triangulated by every camera except c (at least 2 of them), with c's dot
    Ps = [K @ np.c_[R, t] for K, (R, t) in zip(Ks, poses)]
    X3, uv = [], []
    for f in pts:
        others = [k for k in range(len(Ks)) if k != c and not np.isnan(f[k, 0])]
        if len(others) < 2 or np.isnan(f[c, 0]):
            continue
        X = triangulate([Ps[k] for k in others], [f[k] for k in others])
        if max(np.linalg.norm(project(Ks[k], *poses[k], X) - f[k]) for k in others) > max_px:
            continue
        X3.append(X)
        uv.append(f[c])
    return np.array(X3), np.array(uv)


def check(path):
    _, names, Ks, poses, pts = load(path)
    print(f"{len(pts)} frames")
    for c, n in enumerate(names):
        X3, uv = points_without(c, Ks, poses, pts)
        if len(X3) < 10:
            print(f"  cam {n}: only {len(X3)} points seen together with the others")
            continue
        e = np.array([np.linalg.norm(project(Ks[c], *poses[c], X) - p) for X, p in zip(X3, uv)])
        print(f"  cam {n}: {len(X3)} points, error from the other cameras: median {np.median(e):.1f} px, "
              f"90% {np.percentile(e, 90):.1f} px" + ("   <- moved" if np.median(e) > 3 else ""))


def solve(path, name):
    st, names, Ks, poses, pts = load(path)
    c = names.index(name)
    if c == 0:
        sys.exit("camera A defines the coordinate frame: re-place the others instead, or redo the pose step")
    X3, uv = points_without(c, Ks, poses, pts)
    if len(X3) < 30:
        sys.exit(f"only {len(X3)} points seen by camera {name} together with 2 others: record longer, wider")
    before = np.median([np.linalg.norm(project(Ks[c], *poses[c], X) - p) for X, p in zip(X3, uv)])
    rvec0 = cv.Rodrigues(poses[c][0])[0]
    ok, rvec, tvec, inl = cv.solvePnPRansac(X3, uv, Ks[c], None, rvec0.copy(), poses[c][1].reshape(3, 1).copy(),
                                           useExtrinsicGuess=True, reprojectionError=4.0, iterationsCount=500)
    if not ok:
        sys.exit("solvePnP failed")
    inl = inl.ravel()
    rvec, tvec = cv.solvePnPRefineLM(X3[inl], uv[inl], Ks[c], None, rvec, tvec)
    R = cv.Rodrigues(rvec)[0]
    e = np.array([np.linalg.norm(project(Ks[c], R, tvec.ravel(), X) - p) for X, p in zip(X3, uv)])
    turn = np.degrees(np.linalg.norm(cv.Rodrigues(R @ poses[c][0].T)[0]))
    move = np.linalg.norm(-R.T @ tvec.ravel() + poses[c][0].T @ poses[c][1])
    print(f"camera {name}: {len(X3)} points ({len(inl)} inliers), error median {before:.1f} -> {np.median(e):.2f} px "
          f"(90% {np.percentile(e, 90):.2f}); turned {turn:.2f} deg, moved {move * 1000:.0f} mm")
    if "--dry" in sys.argv:
        return
    backup = os.path.join(HERE, time.strftime(f"mocap-state.before-fix{name}-%Y%m%d_%H%M%S.json"))
    json.dump(st, open(backup, "w"), indent=4)
    st["camera_poses"][c] = {"R": R.tolist(), "t": tvec.ravel().tolist()}
    st[f"fix{name}_note"] = (f"cam {name} dat lai bang solvePnP tu diem cac cam khac ({os.path.basename(path)}, "
                            f"{time.strftime('%Y-%m-%d %H:%M')}), xoay {turn:.2f} do")
    json.dump(st, open(STATE, "w"), indent=4)
    print("saved", STATE, "| backup", os.path.basename(backup), "| reload the web page, then learn the drone shape again")


if __name__ == "__main__":
    if sys.argv[1] == "record":
        record(float(sys.argv[2]) if len(sys.argv) > 2 else 40)
    elif sys.argv[1] == "check":
        check(sys.argv[2])
    else:
        solve(sys.argv[2], sys.argv[3])
