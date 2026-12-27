# The backend's world frame (x, y on the floor, z up, as the web page and mocap-state.json
# show it) is a MIRROR image of the room: turning the drone clockwise seen from above makes its
# heading go the wrong way and a right wing down shows as left wing down (yaw_sign_test.py,
# 2026-12-18). The backend calibration (floor, origin) and the web page are built around that
# frame, so it is left alone there and fixed here, where poses leave for the FC or for
# attitude maths.
#
# Right-handed frame used from here on: x as in the backend, y = -y_backend, z up.
# Its NED for ArduPilot: north = x, east = -y_rh = +y_backend, down = -z.
import numpy as np


def to_right_handed(p):
    # one point / vector or an (n, 3) array of backend world coordinates
    p = np.array(p, dtype=float)
    p[..., 1] = -p[..., 1]
    return p


def pos_ned(p):
    x, y, z = p
    return x, y, -z


def vel_ned(v):
    vx, vy, vz = v
    return vx, vy, -vz


def yaw_ned(heading):
    # the backend's "heading" field is -atan2(fwd_y, fwd_x) in the mirrored frame;
    # in the right-handed frame that is +atan2, and NED yaw is the negative of that
    return -heading
