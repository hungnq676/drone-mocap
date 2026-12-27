# Sends the mocap drone pose to ArduPilot as VISION_POSITION_ESTIMATE + VISION_SPEED_ESTIMATE
# and prints once a second what the FC does with it (EKF flags, its local position vs mocap).
#
# The backend's world frame is mirrored; mocap_frame.py turns it into a right-handed one and
# then into NED for ArduPilot (north = +x, east = +y_backend, down = -z).
#
#   conda run --no-capture-output -n mocap python mocap_to_mavlink.py --fc /dev/ttyACM0
import argparse, math, threading, time

import socketio
from pymavlink import mavutil

from mocap_frame import pos_ned, vel_ned, yaw_ned

parser = argparse.ArgumentParser()
parser.add_argument("--fc", default="/dev/ttyACM0", help="serial port or udp:host:port of the FC")
parser.add_argument("--baud", type=int, default=115200)
parser.add_argument("--mocap", default="http://localhost:3001")
parser.add_argument("--rate", type=float, default=50, help="max messages per second")
parser.add_argument("--origin", default="21.0285,105.8542,10", help="fake EKF origin lat,lon,alt")
parser.add_argument("--max-speed", type=float, default=1.5, help="m/s; faster jumps are dropped as bad frames")
parser.add_argument("--max-yaw-rate", type=float, default=180, help="deg/s; faster yaw jumps are dropped")
args = parser.parse_args()

fc = mavutil.mavlink_connection(args.fc, baud=args.baud, source_system=245, source_component=197)


def send_heartbeat():
    # the WiFi bridge only answers peers that have sent it something
    fc.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)


for _ in range(30):
    send_heartbeat()
    if fc.wait_heartbeat(timeout=1):
        break
else:
    raise SystemExit("no heartbeat from the FC")
print("FC sysid", fc.target_system)

lock = threading.Lock()
pose = {"t": 0.0, "pos": None, "vel": None, "yaw": None}
stats = {"rx": 0, "tx": 0, "drop": 0}


class JumpGate:
    # Drops samples that moved or turned further since the last good one than the drone can,
    # e.g. a wrong LED triangle when two LEDs merge in a camera. If samples keep failing for
    # RELOCK_S the drone really is somewhere else (or the last good one was the bad one), so
    # the gate starts again from the new sample.
    POS_SLACK_M = 0.05
    YAW_SLACK = math.radians(10)
    RELOCK_S = 0.3

    def __init__(self, max_speed, max_yaw_rate):
        self.max_speed, self.max_yaw_rate = max_speed, math.radians(max_yaw_rate)
        self.last = None            # (t, pos, yaw) of the last good sample
        self.failing_since = None

    def accept(self, t, pos, yaw):
        if self.last is not None and t - self.last[0] < 0.5:
            dt = t - self.last[0]
            jump = math.dist(pos, self.last[1])
            turn = abs((yaw - self.last[2] + math.pi) % (2 * math.pi) - math.pi)
            if jump > self.POS_SLACK_M + self.max_speed * dt or turn > self.YAW_SLACK + self.max_yaw_rate * dt:
                if self.failing_since is None:
                    self.failing_since = t
                if t - self.failing_since < self.RELOCK_S:
                    return False
        self.last, self.failing_since = (t, pos, yaw), None
        return True


gate = JumpGate(args.max_speed, args.max_yaw_rate)


sio = socketio.Client()


@sio.on("object-points")
def on_points(d):
    if not d["filtered_objects"]:
        return
    k = d["filtered_objects"][0]
    x, y, z = k["pos"]
    vx, vy, vz = k["vel"]
    if not all(math.isfinite(v) for v in (x, y, z, vx, vy, vz, k["heading"])):
        return      # never hand the FC a nan
    t, pos, yaw = time.time(), pos_ned((x, y, z)), yaw_ned(k["heading"])
    with lock:
        stats["rx"] += 1
        if not gate.accept(t, pos, yaw):
            stats["drop"] += 1
            return
        pose.update(t=t, pos=pos, vel=vel_ned((vx, vy, vz)), yaw=yaw)


sio.connect(args.mocap)

lat, lon, alt = (float(v) for v in args.origin.split(","))


def send_origin():
    fc.mav.set_gps_global_origin_send(fc.target_system, int(lat * 1e7), int(lon * 1e7), int(alt * 1000),
                                      int(time.time() * 1e6))


EKF_FLAGS = {1: "att", 2: "velH", 4: "velV", 8: "posH_rel", 16: "posH_abs", 32: "posV_abs",
             64: "posV_agl", 128: "const_pos", 1024: "UNINIT"}

fc_state = {"pos": None, "yaw": None, "ekf": None, "origin": False, "boot_ms": 0}
last_sent_t = 0.0
last_print = time.time()
last_origin = 0.0
period = 1.0 / args.rate

while True:
    # forward the newest mocap sample, at most once per period and never the same one twice
    with lock:
        p = dict(pose)
    now = time.time()
    if p["pos"] and p["t"] != last_sent_t and now - last_sent_t >= period * 0.9 and now - p["t"] < 0.2:
        usec = int(p["t"] * 1e6)
        fc.mav.vision_position_estimate_send(usec, *p["pos"], 0.0, 0.0, p["yaw"])
        fc.mav.vision_speed_estimate_send(usec, *p["vel"])
        last_sent_t = p["t"]
        stats["tx"] += 1

    if not fc_state["origin"] and now - last_origin > 2:
        send_origin()
        last_origin = now

    while True:
        m = fc.recv_match(blocking=False)
        if m is None:
            break
        t = m.get_type()
        if t == "LOCAL_POSITION_NED":
            fc_state["pos"] = (m.x, m.y, m.z)
        elif t == "ATTITUDE":
            fc_state["yaw"] = m.yaw
            # FC rebooted (battery re-plugged): its EKF has no origin again
            if m.time_boot_ms < fc_state["boot_ms"]:
                fc_state["origin"] = False
                print("FC rebooted, sending the origin again")
            fc_state["boot_ms"] = m.time_boot_ms
        elif t == "EKF_STATUS_REPORT":
            fc_state["ekf"] = m.flags
        elif t == "GPS_GLOBAL_ORIGIN":
            fc_state["origin"] = True
        elif t == "STATUSTEXT":
            print("FC:", m.text)

    if now - last_print >= 1.0:
        send_heartbeat()
        # ask for the messages we watch at 5 Hz (cheap, repeats harmlessly)
        for msg_id in (32, 30, 193):
            fc.mav.command_long_send(fc.target_system, fc.target_component,
                                     mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, 200000, 0, 0, 0, 0, 0)
        dt = now - last_print
        line = f"mocap {stats['rx'] / dt:4.0f} Hz -> sent {stats['tx'] / dt:4.0f} Hz, dropped {stats['drop']:2d}"
        if p["pos"]:
            line += f" | mocap NED {p['pos'][0]:+.2f} {p['pos'][1]:+.2f} {p['pos'][2]:+.2f} yaw {math.degrees(p['yaw']):+6.1f}"
        else:
            line += " | no drone from mocap"
        if fc_state["pos"]:
            line += f" | FC {fc_state['pos'][0]:+.2f} {fc_state['pos'][1]:+.2f} {fc_state['pos'][2]:+.2f}"
        if fc_state["yaw"] is not None:
            line += f" yaw {math.degrees(fc_state['yaw']):+6.1f}"
        if fc_state["ekf"] is not None:
            line += " | EKF " + ",".join(n for b, n in EKF_FLAGS.items() if fc_state["ekf"] & b)
        print(line, flush=True)
        stats.update(rx=0, tx=0, drop=0)
        last_print = now
    time.sleep(0.002)
