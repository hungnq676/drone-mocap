# Drone attitude from its 3 LEDs. Takes points in the backend's world frame (x y on the floor,
# z up, mirrored: see mocap_frame.py), does the maths in the right-handed frame and returns
# the body axes back in the backend frame for plotting.
import numpy as np

from mocap_frame import to_right_handed

BASE, LEG = 0.186, 0.115            # LED triangle: front LEDs on the motors, apex above the body centre
APEX_BACK, APEX_UP = 0.053, 0.042   # apex relative to the middle of the front LEDs, in the body frame


def attitude(points, apex_pos):
    # body axes (nose, left, up) from the 3 LEDs; None if the triangle is not there
    P = to_right_handed(np.asarray(points, dtype=float).reshape(-1, 3))
    if len(P) < 3:
        return None
    apex = int(np.argmin(np.linalg.norm(P - to_right_handed(apex_pos), axis=1)))
    others = [i for i in range(len(P)) if i != apex]
    best = None
    for i in others:
        for j in others:
            if i >= j:
                continue
            e = abs(np.linalg.norm(P[i] - P[j]) - BASE) + abs(np.linalg.norm(P[i] - P[apex]) - LEG) \
                + abs(np.linalg.norm(P[j] - P[apex]) - LEG)
            if best is None or e < best[0]:
                best = (e, i, j)
    if best is None or best[0] > 0.06:
        return None
    _, a, b = best
    mid = (P[a] + P[b]) / 2
    # rough nose: perpendicular to the front pair on the floor, pointing away from the apex
    base = P[b] - P[a]
    nose0 = np.array([-base[1], base[0], 0.0])
    if np.dot(nose0, mid - P[apex]) < 0:
        nose0 = -nose0
    left, right = (a, b) if np.cross(nose0, P[a] - mid)[2] > 0 else (b, a)
    y = P[left] - P[right]
    y /= np.linalg.norm(y)
    # apex - mid = -APEX_BACK * nose + APEX_UP * up, both perpendicular to y
    p = P[apex] - mid
    p -= np.dot(p, y) * y
    p /= np.linalg.norm(p)
    L = np.hypot(APEX_BACK, APEX_UP)
    ca, cc = -APEX_BACK / L, APEX_UP / L
    q = np.cross(y, p)
    nose = ca * p + cc * q
    up = cc * p - ca * q
    back = to_right_handed       # flipping y again maps right-handed -> backend frame
    return {
        "nose": back(nose), "left": back(y), "up": back(up), "leds": back(P[[apex, left, right]]),
        "roll": np.degrees(np.arctan2(y[2], up[2])),              # right wing down = +
        "pitch": np.degrees(np.arcsin(np.clip(nose[2], -1, 1))),  # nose up = +
        "yaw": -np.degrees(np.arctan2(nose[1], nose[0])),         # NED yaw, same as the FC shows
    }
