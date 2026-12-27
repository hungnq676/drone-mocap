# Rigid body (drone) tracking from the raw dots of every camera against a learned marker shape.
#
# The stock matcher pairs dots camera by camera with a 15 px epipolar tolerance; the drone's dots are
# only 25-50 px apart at 3.5 m, so it pairs the wrong dots and makes ghost points. Here:
#   1. tolerances follow the calibration (~1.5 px): 4 px, not 15
#   2. the whole shape is fitted at once: a pose (R, o) is accepted only if the projections of ALL the
#      model markers land on dots in the cameras. A marker seen by one camera only (the others blocked by
#      the battery) still counts. Ghosts cannot fit a rigid shape in every camera at once.
#   3. tracking: the next pose is predicted from the last two, and dots are associated with the predicted
#      projections; the full shape search (acquire) only runs at start or after the drone was lost.
# Everything works in the mocap world frame (x, y on the floor, z up, metres): the camera projection
# matrices are rewritten to take world points.
import itertools

import cv2 as cv
import numpy as np

EPI_PX = 4.0          # dot to epipolar line, to propose 3D points (acquire, learn)
CONFIRM_PX = 4.0      # other cameras confirm a proposed 3D point with a dot this close
GATE_PX = 4.0         # a predicted marker projection takes a dot this close
PRED_GATE_PX = 15.0   # first association after a prediction (the drone may have accelerated)
RMS_MAX_PX = 3.5      # accepted fit
MERGE_M = 0.015       # 3D points closer than this are one LED
SHAPE_TOL = 0.02      # marker distance error allowed when matching the shape (acquire)
MAX_TILT = np.radians(50)
FLOOR_Z = -0.03       # reflections on the glossy floor sit below z = 0
MAX_JUMP_M = 0.25     # between two frames; more means a wrong fit


def make_to_world(M):
    # camera-0 frame -> world, exactly like Cameras._to_world: flip x, y, M, then swap y, z
    M = np.asarray(M, float)

    def to_world(p):
        v = M @ np.r_[np.array([-1.0, -1.0, 1.0]) * p, 1.0]
        v = v[:3] / v[3]
        return np.array([v[0], v[2], v[1]])
    return to_world


def world_projections(Ps, to_world):
    # to_world is a rigid transform w = L p + w0; P_world = P [L^T | -L^T w0]
    w0 = to_world(np.zeros(3))
    L = np.column_stack([to_world(e) - w0 for e in np.eye(3)])
    T = np.eye(4)
    T[:3, :3] = L.T
    T[:3, 3] = -L.T @ w0
    return [np.asarray(P, float) @ T for P in Ps]


def _skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def _rodrigues(w):
    return cv.Rodrigues(np.asarray(w, float).reshape(3, 1))[0]


def kabsch(A, B):
    # R, t minimising |R A_i + t - B_i|
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return R, cb - R @ ca


def heading_of(R):
    # nose = body x; same sign convention as DroneLocator._heading / the ESP32 code
    return float(-np.arctan2(R[1, 0], R[0, 0]))


class Geometry:
    # cameras in world coordinates: projection, triangulation, 3D point proposals
    def __init__(self, Ps, to_world):
        self.P = world_projections(Ps, to_world)
        self.F = {}
        for i, j in itertools.combinations(range(len(self.P)), 2):
            C = np.linalg.svd(self.P[i])[2][-1]
            self.F[i, j] = _skew(self.P[j] @ C) @ self.P[j] @ np.linalg.pinv(self.P[i])

    def project(self, c, X):
        h = np.c_[X, np.ones(len(X))] @ self.P[c].T
        return h[:, :2] / h[:, 2:3], h[:, 2]

    def triangulate(self, obs):
        A = []
        for c, (u, v) in obs:
            A += [u * self.P[c][2] - self.P[c][0], v * self.P[c][2] - self.P[c][1]]
        X = np.linalg.svd(np.array(A))[2][-1]
        if abs(X[3]) < 1e-12:
            return None, np.inf
        X = X[:3] / X[3]
        err = 0.0
        for c, uv in obs:
            p, z = self.project(c, X[None])
            if z[0] <= 0:
                return None, np.inf
            err = max(err, float(np.linalg.norm(p[0] - uv)))
        return X, err

    def candidates(self, dots):
        # 3D points proposed by any two cameras, confirmed by the others; [(X, n cameras, worst px)]
        cands = []
        for (i, j), F in self.F.items():
            if len(dots[i]) == 0 or len(dots[j]) == 0:
                continue
            lines = np.c_[dots[i], np.ones(len(dots[i]))] @ F.T
            d = np.abs(lines @ np.c_[dots[j], np.ones(len(dots[j]))].T) / np.linalg.norm(lines[:, :2], axis=1, keepdims=True)
            for a, b in zip(*np.nonzero(d < EPI_PX)):
                obs = [(i, dots[i][a]), (j, dots[j][b])]
                X, err = self.triangulate(obs)
                if X is None or err > CONFIRM_PX:
                    continue
                for c in range(len(dots)):
                    if c in (i, j) or len(dots[c]) == 0:
                        continue
                    p, z = self.project(c, X[None])
                    if z[0] <= 0:
                        continue
                    r = np.linalg.norm(dots[c] - p[0], axis=1)
                    k = int(np.argmin(r))
                    if r[k] < CONFIRM_PX:
                        obs.append((c, dots[c][k]))
                if len(obs) > 2:
                    X2, err2 = self.triangulate(obs)
                    if X2 is not None and err2 <= CONFIRM_PX:
                        X, err = X2, err2
                    else:
                        obs = obs[:2]
                cands.append((X, len(obs), err))
        cands.sort(key=lambda p: (-p[1], p[2]))
        kept = []
        for X, n, err in cands:
            if all(np.linalg.norm(X - k[0]) > MERGE_M for k in kept):
                kept.append((X, n, err))
        return kept


class RigidBodyTracker:
    def __init__(self, Ps, to_world, model):
        self.geo = Geometry(Ps, to_world)
        self.model = np.asarray(model, float)          # (N, 3) markers in the body frame (m)
        self.D = np.linalg.norm(self.model[:, None] - self.model[None], axis=2)
        self.pose = None                               # (R, o) world
        self.prev = None                               # (R, o, t) of the frame before
        self.t = None
        self.lost = 0
        self.resets = 0                                # +1 when the pose is found again after being lost

    # ---- fitting ----
    # observations are arrays: marker index m, camera index c, measured dot uv (n, 2)
    def _associate(self, R, o, dots, gate):
        # per camera, each projected marker takes the nearest free dot within the gate
        X = self.model @ R.T + o
        ms, cs, uvs = [], [], []
        for c, d in enumerate(dots):
            if len(d) == 0:
                continue
            uv, z = self.geo.project(c, X)
            r = np.linalg.norm(uv[:, None] - d[None], axis=2)      # markers x dots
            r[z <= 0] = np.inf
            free_m, free_k = np.ones(len(X), bool), np.ones(len(d), bool)
            for flat in np.argsort(r, axis=None):
                m, k = divmod(int(flat), len(d))
                if r[m, k] >= gate:
                    break
                if free_m[m] and free_k[k]:
                    free_m[m] = free_k[k] = False
                    ms.append(m)
                    cs.append(c)
                    uvs.append(d[k])
        return np.array(ms, int), np.array(cs, int), np.array(uvs, float).reshape(-1, 2)

    def _project_obs(self, R, o, obs, jac=False):
        # projected uv of each observation, and optionally d uv / d (rotation, position)
        ms, cs, _ = obs
        RB = self.model[ms] @ R.T
        X = RB + o
        P = np.stack(self.geo.P)[cs]                                # (n, 3, 4)
        h = np.einsum("nij,nj->ni", P[:, :, :3], X) + P[:, :, 3]
        uv = h[:, :2] / h[:, 2:3]
        if not jac:
            return uv
        # d uv / d X = (A_xy h_z - h_xy A_z) / h_z^2; X = exp(w) R b + o: dX/dw = -[R b]x, dX/do = I
        A = P[:, :, :3]
        dX = (A[:, :2] * h[:, 2, None, None] - h[:, :2, None] * A[:, 2:3]) / (h[:, 2] ** 2)[:, None, None]
        S = np.zeros((len(ms), 3, 3))
        S[:, 0, 1], S[:, 0, 2], S[:, 1, 2] = RB[:, 2], -RB[:, 1], RB[:, 0]
        S[:, 1, 0], S[:, 2, 0], S[:, 2, 1] = -RB[:, 2], RB[:, 1], -RB[:, 0]
        J = np.concatenate([np.einsum("nij,njk->nik", dX, S), dX], axis=2)  # (n, 2, 6)
        return uv, J

    def _refine(self, R, o, dots, gates):
        obs = (np.zeros(0, int), np.zeros(0, int), np.zeros((0, 2)))
        for gate in gates:
            obs = self._associate(R, o, dots, gate)
            if len(obs[0]) < 4:
                return R, o, obs
            for _ in range(3):
                uv, J = self._project_obs(R, o, obs, jac=True)
                r0 = (uv - obs[2]).ravel()
                J = J.reshape(-1, 6)
                # Huber weights: a few px off is normal, far off counts less
                a = np.abs(r0)
                w = np.where(a < 2.0, 1.0, 2.0 / np.maximum(a, 1e-9))
                H = J.T @ (J * w[:, None]) + np.eye(6) * 1e-6
                step = -np.linalg.solve(H, J.T @ (w * r0))
                R = _rodrigues(step[:3]) @ R
                o = o + step[3:]
                if np.abs(step).max() < 1e-7:
                    break
        return R, o, obs

    def _evaluate(self, R, o, obs):
        ms = obs[0]
        if len(ms) < 4:
            return None
        e = np.linalg.norm(self._project_obs(R, o, obs) - obs[2], axis=1)
        seen = np.bincount(ms, minlength=len(self.model))
        sq = np.bincount(ms, weights=e * e, minlength=len(self.model))
        rms = float(np.sqrt(np.mean(e ** 2)))
        tilt = np.arccos(np.clip(R[2, 2], -1, 1))
        X = self.model @ R.T + o
        ok = ((seen > 0).sum() >= min(3, len(self.model)) and len(ms) >= 6 and rms < RMS_MAX_PX
              and tilt < MAX_TILT and X[:, 2].min() > FLOOR_Z)
        return {"ok": bool(ok), "rms": rms, "obs": int(len(ms)), "seen": seen.tolist(),
                "markers": int((seen > 0).sum()), "err_sq": (sq / np.maximum(seen, 1)).tolist(), "_obs": obs}

    def _acquire(self, dots):
        # full search: 3D candidates whose distances match 3 or more model markers
        cands = [c for c in self.geo.candidates(dots) if c[0][2] > FLOOR_Z][:12]
        if len(cands) < 3:
            return None
        C = np.array([c[0] for c in cands])
        DC = np.linalg.norm(C[:, None] - C[None], axis=2)
        best = None
        tried = 0
        for ci in itertools.combinations(range(len(C)), 3):
            if tried > 60:
                break
            for mi in itertools.permutations(range(len(self.model)), 3):
                if (abs(DC[ci[0], ci[1]] - self.D[mi[0], mi[1]]) > SHAPE_TOL or
                        abs(DC[ci[0], ci[2]] - self.D[mi[0], mi[2]]) > SHAPE_TOL or
                        abs(DC[ci[1], ci[2]] - self.D[mi[1], mi[2]]) > SHAPE_TOL):
                    continue
                R, o = kabsch(self.model[list(mi)], C[list(ci)])
                if np.arccos(np.clip(R[2, 2], -1, 1)) > MAX_TILT:
                    continue        # the mirror image of the shape = the drone upside down
                tried += 1
                R, o, obs = self._refine(R, o, dots, [8.0, GATE_PX])
                ev = self._evaluate(R, o, obs)
                # a new lock needs every marker: three dots of another drone easily look like part of this
                # shape; once locked, fewer markers are fine (hidden by the battery for a moment);
                # and each marker in 2+ cameras (a marker one camera sees can take any dot near its ray)
                if ev is None or not ev["ok"] or ev["markers"] < len(self.model) or min(ev["seen"]) < 2:
                    continue
                score = (ev["markers"], ev["obs"], -ev["rms"])
                if self.pose is not None:
                    score = (ev["markers"], ev["obs"] - 2 * min(np.linalg.norm(o - self.pose[1]) / 0.1, 3), -ev["rms"])
                if best is None or score > best[0]:
                    best = (score, R, o, ev)
        return None if best is None else best[1:]

    def update(self, dots, t):
        # dots: per camera [[u, v], ...] undistorted; t: seconds. Returns the fit or None (lost)
        dots = [np.asarray([p for p in d if p is not None and p[0] is not None], float).reshape(-1, 2) for d in dots]
        fit = None
        if self.pose is not None:
            R, o = self.pose
            if self.prev is not None and self.t is not None and t > self.prev[2]:
                # constant velocity prediction of the position (the rotation is kept)
                v = (o - self.prev[1]) / max(self.t - self.prev[2], 1e-3)
                o = o + v * min(t - self.t, 0.05)
            R, o, obs = self._refine(R, o, dots, [PRED_GATE_PX, GATE_PX])
            ev = self._evaluate(R, o, obs)
            if ev is not None and ev["ok"] and np.linalg.norm(o - self.pose[1]) < MAX_JUMP_M:
                fit = (R, o, ev)
        if fit is None:
            fit = self._acquire(dots)
            if fit is not None:
                self.resets += 1
        if fit is None:
            self.lost += 1
            if self.lost > 20:      # 0.2 s: forget the old pose, the next fit is a fresh acquire
                self.pose = self.prev = None
            return None
        R, o, ev = fit
        if self.pose is not None:
            self.prev = (self.pose[0], self.pose[1], self.t)
        self.pose, self.t, self.lost = (R, o), t, 0
        return {"R": R, "pos": o, "heading": heading_of(R), "markers_world": self.model @ R.T + o, **ev}

    # drop-in for DroneLocator.locate: (world points, squared px errors, cameras per point, object or None)
    def locate(self, dots, t=None):
        import time
        fit = self.update(dots, time.monotonic() if t is None else t)
        if fit is None:
            return np.zeros((0, 3)), np.zeros(0), np.zeros(0, int), None
        n = len(self.model)
        obj = {"pos": fit["pos"], "R": fit["R"], "resets": self.resets, "heading": fit["heading"],
               "points": tuple(range(n)), "rms": fit["rms"],
               "markers": fit["markers"], "obs": fit["obs"], "seen": fit["seen"]}
        return fit["markers_world"], np.array(fit["err_sq"]), np.array(fit["seen"]), obj


class MultiTracker:
    # several drones, each with its own learned shape. Each frame the drones are fitted one after the other
    # (the ones already being tracked first) and the dots a fitted drone used are taken away before the next
    # one is fitted, so two drones never share a dot.
    def __init__(self, Ps, to_world, models):
        self.trackers = [RigidBodyTracker(Ps, to_world, m) for m in models]

    def locate(self, dots, t=None):
        import time
        t = time.monotonic() if t is None else t
        dots = [np.asarray([p for p in d if p is not None and p[0] is not None], float).reshape(-1, 2) for d in dots]
        # drones already tracked first, then the not yet found ones with the most markers first (most distinctive)
        order = sorted(range(len(self.trackers)), key=lambda i: (self.trackers[i].pose is None, -len(self.trackers[i].model)))
        W, E, S, objs = [], [], [], []
        for i in order:
            fit = self.trackers[i].update([d.copy() for d in dots], t)
            if fit is None:
                continue
            ms, cs, uvs = fit["_obs"]
            for c, uv in zip(cs, uvs):   # remove the dots this drone used
                if len(dots[c]):
                    k = int(np.argmin(np.linalg.norm(dots[c] - uv, axis=1)))
                    dots[c] = np.delete(dots[c], k, axis=0)
            n0 = sum(len(w) for w in W)
            W.append(fit["markers_world"]); E.append(fit["err_sq"]); S.append(fit["seen"])
            objs.append({"pos": fit["pos"], "R": fit["R"], "resets": self.trackers[i].resets, "heading": fit["heading"],
                         "points": tuple(range(n0, n0 + len(fit["markers_world"]))), "rms": fit["rms"],
                         "markers": fit["markers"], "obs": fit["obs"], "seen": fit["seen"], "droneIndex": i})
        if not W:
            return np.zeros((0, 3)), np.zeros(0), np.zeros(0, int), []
        return np.vstack(W), np.concatenate(E), np.concatenate(S), objs


def learn_model(frames, Ps, to_world, n_markers=4, min_presence=0.6):
    # frames: per frame, per camera the undistorted dots, drone standing still and level, nose towards +x,
    # on a box >= 30 cm high: on the glossy floor the reflections sit 2-4 cm under the LEDs and make
    # steady ghost points of their own.
    # Returns (model in body frame, info) or raises ValueError with a message for the user.
    geo = Geometry(Ps, to_world)
    clusters = []           # [sum X, count, sum err, sum cams]
    used = 0
    for f in frames:
        dots = [np.asarray([p for p in d if p is not None and p[0] is not None], float).reshape(-1, 2) for d in f]
        if sum(len(d) > 0 for d in dots) < 2:
            continue
        used += 1
        for X, n, err in geo.candidates(dots):
            for c in clusters:
                if np.linalg.norm(c[0] / c[1] - X) < MERGE_M:
                    c[0] += X
                    c[1] += 1
                    c[2] += err
                    c[3] += n
                    break
            else:
                clusters.append([X.copy(), 1, err, n])
    if used < 30:
        raise ValueError(f"chỉ {used} khung có đèn ở ≥ 2 cam: bật camera, đặt drone giữa vùng bay rồi học lại")
    steady = []
    for s, n, e, cams in clusters:
        X = s / n
        info = {"world": X, "presence": n / used, "err_px": e / n, "cams": cams / n}
        if info["presence"] >= min_presence and X[2] > FLOOR_Z and info["err_px"] < 3.0:
            steady.append(info)
    # pick the n points that together explain the most camera dots, each dot used once. Close dots make many
    # steady ghosts out of two cameras (err < 2 px too), but a ghost lands on no dot in the other cameras, or
    # on a dot a real LED already uses; the real set explains (almost) every dot of every camera.
    steady.sort(key=lambda p: (-p["cams"], p["err_px"]))
    steady = [p for p in steady if p["presence"] > 0.8][:16] or steady[:16]
    sample = [[np.asarray([q for q in d if q is not None and q[0] is not None], float).reshape(-1, 2) for d in f]
              for f in frames[::max(1, len(frames) // 15)]]
    proj = []                       # per point, per sampled frame, per camera: index of the matched dot or -1
    for p in steady:
        rows = []
        for dots in sample:
            row = []
            for c, d in enumerate(dots):
                uv, z = geo.project(c, p["world"][None])
                if len(d) == 0 or z[0] <= 0:
                    row.append(-1)
                    continue
                r = np.linalg.norm(d - uv[0], axis=1)
                row.append(int(np.argmin(r)) if r.min() < CONFIRM_PX else -1)
            rows.append(row)
        proj.append(rows)
    best = None
    for subset in itertools.combinations(range(len(steady)), min(n_markers, len(steady))):
        W_s = np.array([steady[i]["world"] for i in subset])
        if np.min(np.linalg.norm(W_s[:, None] - W_s[None], axis=2) + np.eye(len(subset))) < 0.04:
            continue
        explained, clashes = 0, 0
        for f in range(len(sample)):
            for c in range(len(sample[f])):
                hit = [proj[i][f][c] for i in subset if proj[i][f][c] >= 0]
                explained += len(set(hit))
                clashes += len(hit) - len(set(hit))
        # two LEDs may share one dot (merged blobs in a camera that sees them in line): no penalty for that
        score = (explained, -clashes, -sum(steady[i]["err_px"] for i in subset))
        if best is None or score > best[0]:
            best = (score, subset)
    pts = [steady[i] for i in best[1]] if best else []
    if len(pts) < n_markers:
        raise ValueError(f"chỉ tìm được {len(pts)} chấm ổn định, cần {n_markers}: kiểm tra mọi đèn đều sáng, "
                         "không bị che, và không có chấm sáng lạ")
    W = np.array([p["world"] for p in pts])
    # body frame: origin = centre of the markers, z = world up (drone level on the box),
    # x = world +x: the drone is put down nose along +x. The rear-to-front direction of the markers only
    # checks that (on an uneven layout, e.g. 1 ring + 2 bars, it is tens of degrees off the nose)
    order = np.argsort(-W[:, 0])
    half = len(W) // 2
    fwd = W[order[:half]].mean(0) - W[order[-half:]].mean(0)
    fwd[2] = 0
    if np.linalg.norm(fwd) < 0.02:
        raise ValueError("không tìm được hướng mũi: đặt drone mũi hướng theo trục x (+x)")
    fwd = fwd / np.linalg.norm(fwd)
    x = np.array([1.0, 0, 0])
    z = np.array([0, 0, 1.0])
    Rb = np.column_stack([x, np.cross(z, x), z])     # body -> world
    origin = W.mean(0)
    model = (W - origin) @ Rb
    warnings = []
    if np.degrees(np.arccos(np.clip(fwd[0], -1, 1))) > 45:
        warnings.append("mũi drone lệch > 30° so với trục +x: kiểm tra drone đặt đúng hướng chưa")
    if W[:, 2].min() < 0.15:
        warnings.append("drone đang sát sàn: phản chiếu trên sàn bóng dễ làm sai, nên đặt drone lên hộp cao ≥ 30 cm rồi học lại")
    D = np.linalg.norm(model[:, None] - model[None], axis=2)
    # a proper rotation (not upside down) that maps the shape onto itself = nose/tail confusion
    for perm in itertools.permutations(range(len(model))):
        if list(perm) == list(range(len(model))):
            continue
        R, t = kabsch(model, model[list(perm)])
        if R[2, 2] > np.cos(MAX_TILT) and np.sqrt(np.mean(np.sum((model @ R.T + t - model[list(perm)]) ** 2, 1))) < 0.012:
            warnings.append("hình các chấm gần như đối xứng xoay: mocap có thể nhầm đầu/đuôi, đổi 1 chấm (vd. 1 thanh dùng first 2)")
            break
    info = {
        "markers_body_mm": np.round(model * 1000, 1).tolist(),
        "markers_world": np.round(W, 4).tolist(),
        "presence": [round(p["presence"], 2) for p in pts],
        "err_px": [round(p["err_px"], 2) for p in pts],
        "cams": [round(p["cams"], 1) for p in pts],
        "distances_mm": [{"pair": f"{i + 1}-{j + 1}", "mm": round(float(D[i, j]) * 1000, 1)}
                         for i, j in itertools.combinations(range(len(model)), 2)],
        "heading_deg": 0.0,     # by definition (x = world +x when learned)
        "layout_deg": round(float(np.degrees(np.arctan2(fwd[1], fwd[0]))), 1),
        "frames": used, "warnings": warnings,
    }
    return model, info


def shape_overlap_mm(a, b):
    # how well the smaller marker shape fits onto part of the other one, both level (rms mm, best match):
    # under ~15 mm the trackers may take one drone for the other
    a, b = np.asarray(a, float), np.asarray(b, float)
    if len(a) > len(b):
        a, b = b, a
    best = np.inf
    for perm in itertools.permutations(range(len(b)), len(a)):
        R, t = kabsch(a, b[list(perm)])
        if R[2, 2] < np.cos(MAX_TILT):
            continue
        best = min(best, float(np.sqrt(np.mean(np.sum((a @ R.T + t - b[list(perm)]) ** 2, 1)))))
    return best * 1000
