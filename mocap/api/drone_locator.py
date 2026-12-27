# Finds the drone's 3-LED triangle from the raw dots of every camera, using the known
# triangle shape instead of matching dots camera-by-camera first.
#
# Why: the stock matcher starts from camera 0 and keeps one 3D point per dot. When two
# LEDs merge into one blob in a camera, or an LED is only seen by two of the cameras,
# it loses a LED and the triangle is gone. Here every pair of cameras proposes 3D points
# (any two cameras that see a LED are enough), other cameras then confirm them, and the
# triangle is picked among all those points by shape, camera support and closeness to
# where the drone was last frame.
import itertools

import numpy as np

# LED triangle (metres): front LEDs on the two front motors, apex LED above the body centre
BASE = 0.186
LEG = 0.115
APEX_UP = 0.042

EPI_PX = 5.0         # max distance of a dot from the epipolar line to pair it
REPROJ_PX = 6.0      # max reprojection error for a camera to confirm a 3D point
MERGE_M = 0.02       # 3D points closer than this are the same LED (4 cm swallows real LEDs into ghosts)
SHAPE_TOL = 0.025    # max error of each triangle edge
MAX_TILT = np.radians(45)   # the drone never banks this far indoors; steeper "triangles" are ghosts


def _skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


class DroneLocator:
    def __init__(self, Ps, to_world):
        # Ps: 3x4 projection matrices of the (undistorted) cameras
        # to_world: maps a camera-frame point to the mocap world (x, y on the floor, z up)
        self.Ps = [np.asarray(P, dtype=float) for P in Ps]
        self.to_world = to_world
        self.F = {}
        for i, j in itertools.combinations(range(len(Ps)), 2):
            C = np.linalg.svd(self.Ps[i])[2][-1]
            self.F[i, j] = _skew(self.Ps[j] @ C) @ self.Ps[j] @ np.linalg.pinv(self.Ps[i])
        self.last_pos = None
        self.last_heading = None

    def _triangulate(self, obs):
        A = []
        for c, (u, v) in obs:
            P = self.Ps[c]
            A += [u * P[2] - P[0], v * P[2] - P[1]]
        X = np.linalg.svd(np.array(A))[2][-1]
        if abs(X[3]) < 1e-12:
            return None, np.inf
        X = X[:3] / X[3]
        err = 0.0
        for c, uv in obs:
            h = self.Ps[c] @ np.r_[X, 1]
            if h[2] <= 0:           # behind the camera
                return None, np.inf
            err = max(err, np.linalg.norm(h[:2] / h[2] - uv))
        return X, err

    def candidates(self, dots):
        # dots[c]: list of (u, v) of camera c. Returns a list of 3D points (camera frame)
        # with the cameras that see them and the worst reprojection error.
        dots = [np.asarray(d, dtype=float).reshape(-1, 2) for d in dots]
        cands = []
        for (i, j), F in self.F.items():
            if len(dots[i]) == 0 or len(dots[j]) == 0:
                continue
            # epipolar distance of every dot of j to the line of every dot of i
            hi = np.c_[dots[i], np.ones(len(dots[i]))]
            lines = hi @ F.T                                   # rows: a, b, c in image j
            hj = np.c_[dots[j], np.ones(len(dots[j]))]
            d = np.abs(lines @ hj.T) / np.linalg.norm(lines[:, :2], axis=1, keepdims=True)
            for a, b in zip(*np.nonzero(d < EPI_PX)):
                obs = [(i, dots[i][a]), (j, dots[j][b])]
                X, err = self._triangulate(obs)
                if X is None or err > REPROJ_PX:
                    continue
                # let the other cameras confirm it with their closest dot
                for c in range(len(dots)):
                    if c in (i, j) or len(dots[c]) == 0:
                        continue
                    h = self.Ps[c] @ np.r_[X, 1]
                    if h[2] <= 0:
                        continue
                    r = np.linalg.norm(dots[c] - h[:2] / h[2], axis=1)
                    k = np.argmin(r)
                    if r[k] < REPROJ_PX:
                        obs.append((c, dots[c][k]))
                if len(obs) > 2:
                    X2, err2 = self._triangulate(obs)
                    if X2 is None or err2 > REPROJ_PX:
                        obs = obs[:2]
                    else:
                        X, err = X2, err2
                cands.append((X, frozenset(c for c, _ in obs), err))

        # same LED proposed by several camera pairs: keep the best supported one
        cands.sort(key=lambda p: (-len(p[1]), p[2]))
        kept = []
        for X, cams, err in cands:
            if all(np.linalg.norm(X - k[0]) > MERGE_M for k in kept):
                kept.append((X, cams, err))
        return kept

    def locate(self, dots):
        # returns (world points, errors, n cameras per point, object dict or None)
        cands = self.candidates(dots)
        if not cands:
            return np.zeros((0, 3)), np.zeros(0), np.zeros(0, int), None
        W = np.array([self.to_world(c[0]) for c in cands])
        errs = np.array([c[2] for c in cands])
        ncam = np.array([len(c[1]) for c in cands])
        obj = self._fit_triangle(W, ncam)
        return W, errs, ncam, obj

    def _fit_triangle(self, W, ncam):
        valid = np.nonzero(W[:, 2] > -0.03)[0]         # floor reflections sit below z = 0
        if len(valid) < 3:
            return None
        D = np.linalg.norm(W[:, None] - W[None], axis=2)
        best = None
        for a, b in itertools.combinations(valid, 2):
            e_base = abs(D[a, b] - BASE)
            if e_base > SHAPE_TOL or abs(W[a, 2] - W[b, 2]) > BASE * np.sin(MAX_TILT):
                continue
            mid = (W[a] + W[b]) / 2
            for apex in valid:
                if apex in (a, b):
                    continue
                e = np.array([e_base, abs(D[apex, a] - LEG), abs(D[apex, b] - LEG)])
                if np.any(e > SHAPE_TOL):
                    continue
                # apex is 4.2 cm above the base line: reject shapes flipped upside down
                if W[apex, 2] - mid[2] < -0.01:
                    continue
                heading = self._heading(W[apex], W[a], W[b])
                score = e.sum()
                # ghosts from wrong dot pairs are seen by two cameras only
                score += 0.03 * sum(ncam[[a, b, apex]] < 3)
                if self.last_pos is not None:
                    score += 0.05 * min(np.linalg.norm(W[apex] - self.last_pos), 0.5)
                if self.last_heading is not None:
                    turn = abs((heading - self.last_heading + np.pi) % (2 * np.pi) - np.pi)
                    score += 0.03 * min(turn / np.radians(30), 1)
                if best is None or score < best[0]:
                    best = (score, apex, a, b, e, heading)
        if best is None:
            return None
        _, apex, a, b, e, heading = best
        self.last_pos, self.last_heading = W[apex], heading
        return {
            "pos": W[apex],
            "heading": heading,
            "points": (apex, a, b),
            "shape_error": float(e.max()),
        }

    @staticmethod
    def _heading(apex, a, b):
        # nose is perpendicular to the front pair, on the side away from the apex;
        # same sign convention as locate_objects in helpers.py
        front = (a + b) / 2
        base = b - a
        forward = np.array([-base[1], base[0], 0.0])
        if np.dot(forward[:2], (front - apex)[:2]) < 0:
            forward = -forward
        return -np.arctan2(forward[1], forward[0])
