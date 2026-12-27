# Pre-flight check of the mocap against the FC's own sensors. Run it next to
# mocap_to_mavlink.py, hold the drone by hand (props off) and tilt / turn / lift it.
#
# Every second it prints:
#   mocap   : frames/s, how often the drone was found, LED triangle edge error, position jitter
#   height  : mocap z minus the rangefinder (should stay constant, the LED sits ~9 cm above it)
#   roll    : roll from the 3 LEDs vs the FC IMU roll (should follow each other)
#   yaw     : mocap NED yaw minus FC yaw (the offset should stay constant while you turn it)
#   EKF     : EKF position minus mocap, when the EKF is on the mocap source set
# and at the end (Ctrl+C) a PASS / CHECK summary.
#
#   conda run --no-capture-output -n mocap python mocap_check.py --fc udpout:192.168.88.216:14555
import argparse, itertools, math, threading, time
from collections import deque

import numpy as np
import socketio
from pymavlink import mavutil

from drone_attitude import attitude
from mocap_frame import pos_ned, yaw_ned

BASE, LEG = 0.186, 0.115   # LED triangle: front LEDs on the motors, apex LED on top of the body

parser = argparse.ArgumentParser()
parser.add_argument("--fc", default="udpout:192.168.88.216:14555")
parser.add_argument("--baud", type=int, default=115200)
parser.add_argument("--mocap", default="http://localhost:3001")
args = parser.parse_args()

lock = threading.Lock()
win = {"frames": 0, "found": 0, "edge_err": [], "pos": [], "roll": [], "yaw": [], "z": []}
total = {"frames": 0, "found": 0}


def triangle(points):
    # best apex / front pair among the points, same rule as locate_objects
    best = None
    for apex, a, b in itertools.permutations(range(len(points)), 3):
        if a > b:
            continue
        P = points
        e = np.array([np.linalg.norm(P[apex] - P[a]) - LEG, np.linalg.norm(P[apex] - P[b]) - LEG,
                      np.linalg.norm(P[a] - P[b]) - BASE])
        if best is None or np.abs(e).sum() < np.abs(best[0]).sum():
            best = (e, apex, a, b)
    return best


sio = socketio.Client()


@sio.on("object-points")
def on_points(d):
    with lock:
        win["frames"] += 1
        total["frames"] += 1
        if not d["objects"]:
            return
        win["found"] += 1
        total["found"] += 1
        o = d["objects"][0]
        P = np.array(d["object_points"], dtype=float)
        if len(P) >= 3:
            e, apex, a, b = triangle(P)
            win["edge_err"].append(np.abs(e).max())
            att = attitude(P, np.array(o["pos"]))
            if att:
                win["roll"].append((time.time(), math.radians(att["roll"])))
        win["pos"].append(o["pos"])
        win["yaw"].append((time.time(), yaw_ned(o["heading"])))
        win["z"].append((time.time(), o["pos"][2]))


sio.connect(args.mocap)

fc = mavutil.mavlink_connection(args.fc, baud=args.baud, source_system=244, source_component=196)
for _ in range(30):
    fc.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
    if fc.wait_heartbeat(timeout=1):
        break
else:
    raise SystemExit("no heartbeat from the FC")
print("FC sysid", fc.target_system)

fc_att = deque(maxlen=200)    # (t, roll, yaw)
fc_rng = deque(maxlen=200)    # (t, metres)
fc_pos = {"ned": None, "flags": 0}
mocap_ned = {"v": None}

hist = {"height_off": [], "roll_err": [], "yaw_off": [], "edge": [], "found": [], "ekf_err": []}


def nearest(buf, t, max_dt=0.1):
    if not buf:
        return None
    s = min(buf, key=lambda x: abs(x[0] - t))
    return s if abs(s[0] - t) < max_dt else None


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


last = time.time()
try:
    while True:
        m = fc.recv_match(blocking=True, timeout=0.05)
        now = time.time()
        if m is not None:
            t = m.get_type()
            if t == "ATTITUDE":
                fc_att.append((now, m.roll, m.yaw))
            elif t == "DISTANCE_SENSOR":
                fc_rng.append((now, m.current_distance / 100.0))
            elif t == "LOCAL_POSITION_NED":
                fc_pos["ned"] = (m.x, m.y, m.z)
            elif t == "EKF_STATUS_REPORT":
                fc_pos["flags"] = m.flags
            elif t == "STATUSTEXT":
                print("FC:", m.text)

        if now - last < 1.0:
            continue
        dt, last = now - last, now
        fc.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        for msg_id, us in ((30, 50000), (132, 50000), (32, 200000), (193, 500000)):
            fc.mav.command_long_send(fc.target_system, fc.target_component,
                                     mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, us, 0, 0, 0, 0, 0)

        with lock:
            w = {k: (list(v) if isinstance(v, list) else v) for k, v in win.items()}
            for k in win:
                win[k] = [] if isinstance(win[k], list) else 0

        line = f"mocap {w['frames'] / dt:3.0f} fps, found {100 * w['found'] / max(1, w['frames']):3.0f}%"
        if w["edge_err"]:
            line += f", tri err {100 * np.median(w['edge_err']):.1f} cm"
            hist["edge"].append(np.median(w["edge_err"]))
        hist["found"].append(w["found"] / max(1, w["frames"]))
        if len(w["pos"]) > 3:
            line += f", jitter {100 * np.linalg.norm(np.std(w['pos'], axis=0)):.1f} cm"

        offs = [z - r[1] for tz, z in w["z"] if (r := nearest(fc_rng, tz))]
        if offs:
            line += f" | height-rng {100 * np.median(offs):+5.1f} cm"
            hist["height_off"].append(np.median(offs))
        rerr = [math.degrees(wrap(rl - a[1])) for tr, rl in w["roll"] if (a := nearest(fc_att, tr))]
        if rerr:
            mr = [math.degrees(rl) for _, rl in w["roll"]]
            line += f" | roll mocap {np.median(mr):+5.1f} err {np.median(rerr):+5.1f} deg"
            hist["roll_err"].append(np.median(rerr))
        yoff = [math.degrees(wrap(y - a[2])) for ty, y in w["yaw"] if (a := nearest(fc_att, ty))]
        if yoff:
            line += f" | yaw offset {np.median(yoff):+6.1f} deg"
            hist["yaw_off"].append(np.median(yoff))
        if fc_pos["ned"] and w["pos"]:
            x, y, z = w["pos"][-1]
            e = np.subtract(fc_pos["ned"], pos_ned((x, y, z)))
            line += f" | EKF-mocap {100 * np.linalg.norm(e[:2]):5.1f} cm"
            hist["ekf_err"].append(np.linalg.norm(e[:2]))
        print(line, flush=True)
except KeyboardInterrupt:
    pass

print("\n===== summary =====")


def verdict(ok):
    return "PASS " if ok else "CHECK"


if hist["found"]:
    f = np.mean(hist["found"])
    print(f"{verdict(f > 0.95)} drone found {100 * f:.0f}% of frames (want > 95%)")
if hist["edge"]:
    e = np.median(hist["edge"])
    print(f"{verdict(e < 0.015)} LED triangle error {100 * e:.1f} cm (want < 1.5 cm)")
if len(hist["height_off"]) > 3:
    h = np.array(hist["height_off"])
    print(f"{verdict(np.std(h) < 0.02)} mocap height - rangefinder {100 * np.median(h):+.1f} cm, spread {100 * np.std(h):.1f} cm"
          " (offset ~ +9 cm, spread < 2 cm; lift the drone during the test)")
if len(hist["roll_err"]) > 3:
    r = np.array(hist["roll_err"])
    print(f"{verdict(np.std(r) < 3)} roll mocap - IMU {np.median(r):+.1f} deg, spread {np.std(r):.1f} deg"
          " (spread < 3 deg while tilting it; a sign error shows as a big spread)")
if len(hist["yaw_off"]) > 3:
    y = np.unwrap(np.radians(hist["yaw_off"]))
    print(f"{verdict(np.degrees(np.std(y)) < 5)} yaw offset spread {np.degrees(np.std(y)):.1f} deg"
          " (< 5 deg while turning it; it only matches 0 once the EKF uses the mocap yaw)")
if hist["ekf_err"]:
    print(f"      EKF - mocap horizontal {100 * np.median(hist['ekf_err']):.0f} cm (only meaningful with ch8 on the mocap set)")
