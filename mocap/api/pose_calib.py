# Camera pose (extrinsic) calibration from one LED moved around the room.
#
# Replaces the stock pairwise chain (camera i -> i+1 from the fundamental matrix, each pair with its own
# unknown scale) followed by a slow bundle adjustment on 600 points:
#   1. cameras 0 and 1 from the essential matrix, triangulate the LED positions they both saw
#   2. every other camera placed against those 3D points with solvePnP (one common scale)
#   3. joint bundle adjustment of all camera poses and all LED positions (sparse jacobian), drop
#      outliers, adjust again
# Image points must already be undistorted pixel coordinates (projection = K [R|t], no distortion).
import cv2 as cv
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

MAX_BA_POINTS = 4000


def _to_array(image_points):
    # [[ [x, y] or [None, None] per camera ] per frame] -> (N, C, 2) float with nan for missing
    a = np.array([[[np.nan, np.nan] if p[0] is None else p for p in frame] for frame in image_points], dtype=float)
    return a


def _triangulate(Ps, pts):
    # linear triangulation of one point from >= 2 cameras
    A = []
    for P, (x, y) in zip(Ps, pts):
        A.append(x * P[2] - P[0])
        A.append(y * P[2] - P[1])
    X = np.linalg.svd(np.array(A))[2][-1]
    return X[:3] / X[3]


def _triangulate_all(pts, Ks, poses, cams_ready):
    N = len(pts)
    X = np.full((N, 3), np.nan)
    Ps = [K @ np.c_[cv.Rodrigues(r)[0], t] if r is not None else None for K, (r, t) in zip(Ks, poses)]
    for n in range(N):
        cams = [c for c in cams_ready if not np.isnan(pts[n, c, 0])]
        if len(cams) >= 2:
            X[n] = _triangulate([Ps[c] for c in cams], [pts[n, c] for c in cams])
    return X


def _project(X, K, rvec, tvec):
    R = cv.Rodrigues(rvec)[0]
    Xc = X @ R.T + tvec
    uv = Xc[:, :2] / Xc[:, 2:3]
    return uv * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]], Xc[:, 2]


def reprojection_errors(pts, Ks, poses, X):
    # per observation pixel error, (N, C) with nan where the camera did not see the point
    err = np.full(pts.shape[:2], np.nan)
    for c, (K, (r, t)) in enumerate(zip(Ks, poses)):
        uv, z = _project(X, K, r, t)
        e = np.linalg.norm(uv - pts[:, c], axis=1)
        e[z <= 0] = 1e3  # behind the camera
        err[:, c] = e
    return err


def _bundle_adjust(pts, Ks, poses, X, f_scale=2.0):
    C = len(Ks)
    obs = np.argwhere(~np.isnan(pts[:, :, 0]))  # (point, camera)
    n_pts = len(X)
    x0 = np.concatenate([np.r_[poses[c][0], poses[c][1]] for c in range(1, C)] + [X.ravel()])
    scale0 = np.linalg.norm(poses[1][1])

    def unpack(x):
        ps = [(np.zeros(3), np.zeros(3))] + [(x[6 * (c - 1):6 * (c - 1) + 3], x[6 * (c - 1) + 3:6 * c]) for c in range(1, C)]
        return ps, x[6 * (C - 1):].reshape(-1, 3)

    def residuals(x):
        ps, Xs = unpack(x)
        res = np.empty((len(obs), 2))
        for c in range(C):
            sel = obs[:, 1] == c
            uv, _ = _project(Xs[obs[sel, 0]], Ks[c], *ps[c])
            res[sel] = uv - pts[obs[sel, 0], c]
        # camera 0 is the origin; the overall scale is free, keep |t1| where it started
        return np.r_[res.ravel(), 100.0 * (np.linalg.norm(ps[1][1]) - scale0)]

    m = len(obs) * 2 + 1
    A = lil_matrix((m, len(x0)), dtype=int)
    for k, (p, c) in enumerate(obs):
        if c > 0:
            A[2 * k:2 * k + 2, 6 * (c - 1):6 * c] = 1
        A[2 * k:2 * k + 2, 6 * (C - 1) + 3 * p:6 * (C - 1) + 3 * p + 3] = 1
    A[m - 1, 3:6] = 1
    r = least_squares(residuals, x0, jac_sparsity=A, loss="huber", f_scale=f_scale, x_scale="jac",
                      method="trf", ftol=1e-8, xtol=1e-8, max_nfev=200)
    ps, Xs = unpack(r.x)
    return ps, Xs


def calibrate(image_points, Ks, log=print):
    pts = _to_array(image_points)
    Ks = [np.asarray(K, float) for K in Ks]
    C = pts.shape[1]
    vis = ~np.isnan(pts[:, :, 0])
    log(f"pose: {len(pts)} frames, seen by camera: {vis.sum(0).tolist()}, by >=2 cameras: {(vis.sum(1) >= 2).sum()}")

    # 1. cameras 0 and 1
    both = vis[:, 0] & vis[:, 1]
    n0 = cv.undistortPoints(pts[both, 0].reshape(-1, 1, 2), Ks[0], None)
    n1 = cv.undistortPoints(pts[both, 1].reshape(-1, 1, 2), Ks[1], None)
    thr = 2.0 / Ks[0][0, 0]
    E, mask = cv.findEssentialMat(n0, n1, np.eye(3), method=cv.RANSAC, prob=0.99999, threshold=thr)
    _, R1, t1, mask = cv.recoverPose(E, n0, n1, np.eye(3), mask=mask)
    log(f"pose: cameras 0-1 share {both.sum()} points, {int((mask > 0).sum())} fit the essential matrix")
    poses = [(np.zeros(3), np.zeros(3)), (cv.Rodrigues(R1)[0].ravel(), t1.ravel())] + [(None, None)] * (C - 2)
    ready = [0, 1]
    X = _triangulate_all(pts, Ks, poses, ready)

    # 2. other cameras against the 3D points
    for c in range(2, C):
        sel = vis[:, c] & ~np.isnan(X[:, 0])
        if sel.sum() < 6:
            raise ValueError(f"camera {c} shares only {sel.sum()} points with cameras {ready}")
        ok, rvec, tvec, inl = cv.solvePnPRansac(X[sel], pts[sel, c], Ks[c], None, reprojectionError=8.0,
                                                iterationsCount=500, flags=cv.SOLVEPNP_EPNP)
        if not ok:
            raise ValueError(f"camera {c}: solvePnP failed")
        rvec, tvec = cv.solvePnPRefineLM(X[sel][inl.ravel()], pts[sel, c][inl.ravel()], Ks[c], None, rvec, tvec)
        log(f"pose: camera {c} placed from {sel.sum()} points ({len(inl)} inliers)")
        poses[c] = (rvec.ravel(), tvec.ravel())
        ready.append(c)
        X = _triangulate_all(pts, Ks, poses, ready)

    # 3. bundle adjustment on a subset, dropping outliers between rounds
    keep = np.where((vis.sum(1) >= 2) & ~np.isnan(X[:, 0]))[0]
    if len(keep) > MAX_BA_POINTS:
        keep = keep[np.linspace(0, len(keep) - 1, MAX_BA_POINTS).astype(int)]
    sub, Xs = pts[keep].copy(), X[keep]
    for rnd in range(3):
        err = reprojection_errors(sub, Ks, poses, Xs)
        med = np.nanmedian(err)
        bad = err > max(3 * med, 3.0)
        sub[bad] = np.nan
        good = (~np.isnan(sub[:, :, 0])).sum(1) >= 2
        sub, Xs = sub[good], Xs[good]
        log(f"pose: round {rnd + 1}: median error {med:.2f} px, dropped {int(bad.sum())} observations, {len(sub)} points left")
        poses, Xs = _bundle_adjust(sub, Ks, poses, Xs)

    # final error on every point
    X = _triangulate_all(pts, Ks, poses, list(range(C)))
    err = reprojection_errors(pts, Ks, poses, X)
    e = err[~np.isnan(err)]
    stats = {"points": int((~np.isnan(X[:, 0])).sum()), "median_px": float(np.median(e)),
             "p90_px": float(np.percentile(e, 90)), "per_camera_median_px": [float(np.nanmedian(err[:, c])) for c in range(C)]}
    log(f"pose: final median {stats['median_px']:.2f} px, 90% under {stats['p90_px']:.2f} px, per camera "
        f"{[round(v, 2) for v in stats['per_camera_median_px']]}")
    camera_poses = [{"R": cv.Rodrigues(r)[0], "t": np.asarray(t, float).ravel()} for r, t in poses]
    return camera_poses, stats


if __name__ == "__main__":
    # recompute from a saved point file: python pose_calib.py calib_points/points_<date>.json [--reset]
    # (writes mocap-state.json; restart index.py or reload the page to see the new poses)
    import json
    import os
    import sys
    here = os.path.dirname(os.path.abspath(__file__))
    state_path = os.path.join(here, "mocap-state.json")
    if "--reset" not in sys.argv and "scale_m_per_unit" in json.load(open(state_path)):
        sys.exit("mocap-state.json already has scale, floor and origin; recomputing the poses erases them "
                 "(they must be redone). Add --reset to do it anyway.")
    intr = json.load(open(os.path.expanduser("~/RL/mocap/cam_settings/obsbot_intrinsics.json")))
    Ks = [intr[n]["intrinsic_matrix"] for n in sorted(intr)]
    camera_poses, stats = calibrate(json.load(open(sys.argv[1])), Ks)
    state = json.load(open(state_path)) if os.path.exists(state_path) else {}
    state.update(camera_poses=[{k: v.tolist() for k, v in p.items()} for p in camera_poses],
                 to_world_coords_matrix=np.eye(4).tolist(), pose_stats=stats, pose_points=os.path.basename(sys.argv[1]))
    json.dump(state, open(state_path, "w"), indent=4)
    print("saved", state_path)
