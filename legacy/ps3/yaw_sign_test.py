# Checks that the mocap turns the same way as the FC gyro and tilts the same way as the IMU.
# Hold the drone (props off, battery in) in the mocap area, then:
#   1. turn it slowly CLOCKWISE seen from above, about 90 deg, and back
#   2. tilt it RIGHT wing down about 20 deg, and back
# Prints once a second how much each side thinks it turned / rolled since the start.
#
#   ~/miniconda3/envs/mocap/bin/python yaw_sign_test.py --fc udpout:192.168.88.216:14555
import argparse, math, threading, time

import numpy as np
import socketio
from pymavlink import mavutil

from drone_attitude import attitude
from mocap_frame import yaw_ned

parser = argparse.ArgumentParser()
parser.add_argument("--fc", default="udpout:192.168.88.216:14555")
parser.add_argument("--mocap", default="http://localhost:3001")
parser.add_argument("--seconds", type=float, default=40)
args = parser.parse_args()

lock = threading.Lock()
mo = {"heading": None, "roll": None}
sio = socketio.Client()


@sio.on("object-points")
def on_points(d):
    if not d["objects"]:
        return
    o = d["objects"][0]
    att = attitude(d["object_points"], np.array(o["pos"]))
    with lock:
        mo["heading"] = yaw_ned(o["heading"])             # what goes to the FC as NED yaw
        mo["roll"] = math.radians(att["roll"]) if att else None


sio.connect(args.mocap)
fc = mavutil.mavlink_connection(args.fc, baud=115200, source_system=243)
for _ in range(20):
    fc.mav.heartbeat_send(18, 8, 0, 0, 0)
    if fc.wait_heartbeat(timeout=1):
        break
fc.mav.command_long_send(fc.target_system, 1, 511, 0, 30, 20000, 0, 0, 0, 0, 0)   # ATTITUDE 50 Hz


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# turned angles: sum of per-sample changes; mocap steps over 30 deg are a flipped triangle, skipped
fc_turn, fc_prev, fc_roll = 0.0, None, None
mo_turn, mo_prev = 0.0, None
pairs = []              # (fc roll, mocap roll) for the sign check
t0 = last_print = time.time()
print("time | FC turned | mocap turned (NED yaw) || IMU roll | mocap roll   (all deg)")
while time.time() - t0 < args.seconds:
    m = fc.recv_match(type="ATTITUDE", blocking=True, timeout=0.1)
    now = time.time()
    if m is not None:
        if fc_prev is not None:
            fc_turn += wrap(m.yaw - fc_prev)
        fc_prev, fc_roll = m.yaw, m.roll
    with lock:
        h, r = mo["heading"], mo["roll"]
    if h is not None:
        if mo_prev is not None and abs(wrap(h - mo_prev)) < math.radians(30):
            mo_turn += wrap(h - mo_prev)
        mo_prev = h
    if now - last_print >= 1.0 and fc_roll is not None:
        last_print = now
        fc.mav.heartbeat_send(18, 8, 0, 0, 0)
        if r is not None:
            pairs.append((fc_roll, r))
        print(f"{now - t0:4.0f}s | {math.degrees(fc_turn):+7.1f} | {math.degrees(mo_turn):+7.1f} || "
              f"{math.degrees(fc_roll):+6.1f} | " + (f"{math.degrees(r):+6.1f}" if r is not None else "  ---"), flush=True)
sio.disconnect()
P = np.degrees(np.array(pairs)) if pairs else np.zeros((0, 2))
big = P[np.abs(P[:, 0]) > 8] if len(P) else P
print("\nturn: FC %+.0f deg, mocap %+.0f deg -> %s" % (math.degrees(fc_turn), math.degrees(mo_turn),
      "same direction" if fc_turn * mo_turn > 0 else "OPPOSITE"))
if len(big):
    same = np.mean(np.sign(big[:, 0]) == np.sign(big[:, 1]))
    print(f"roll: {len(big)} samples tilted > 8 deg, mocap same sign as IMU in {100 * same:.0f}%")
