# RadioMaster (EdgeTX USB joystick) -> PC -> WiFi -> ESP32 bridge -> ArduCopter, over MAVLink.
#
# Joystick: reads /dev/input/js* (the radio in "USB Joystick" mode), 8 axes = the radio's channels 1-8.
# DroneLink: UDP to the ESP32 bridge (esp32_mavlink_bridge: it broadcasts the FC's MAVLink to port 14550
# until a client talks to its port 14555, then answers that client). Sends a GCS heartbeat (1 Hz) and,
# only while "override" is switched on in the page, the sticks at 50 Hz: as UDP packets the bridge sends on
# to the FC as a CRSF receiver (default), or as RC_CHANNELS_OVERRIDE.
# Reads HEARTBEAT (armed, mode), SYS_STATUS (battery), RC_CHANNELS (what the FC really gets), STATUSTEXT.
#
# Safety: kill = forced disarm (MAV_CMD_COMPONENT_ARM_DISARM, 21196), stops the motors even in the air.
# Sent from the page button, the space bar, or a radio switch (kill channel). Override stops when the
# radio is unplugged or silent for 0.3 s; ArduCopter then drops the override after RC_OVERRIDE_TIME (3 s)
# and runs its own radio failsafe.
import array
import fcntl
import glob
import os
import socket
import struct
import math
import threading
import time

import numpy as np

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

DRONE_IP = os.environ.get("MOCAP_DRONE_IP", "192.168.88.216")   # fallback when the broadcast is not heard
DRONE_SYSID = int(os.environ.get("MOCAP_DRONE_SYSID", "1"))      # only this FC's bridge: other drones broadcast too
# drone N = FC sysid N = mocap shape "Con N"; address used when its broadcast is not heard
DRONE_IPS = {1: DRONE_IP, 2: os.environ.get("MOCAP_DRONE2_IP", "192.168.88.244")}
SELECTED_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "link-drone.txt")   # the page's choice, kept


def _saved_sysid():
    try:
        with open(SELECTED_FILE) as f:
            n = int(f.read().strip())
        return n if n in DRONE_IPS else DRONE_SYSID
    except (OSError, ValueError):
        return DRONE_SYSID
RC_PORT = 14600          # the bridge turns these packets into CRSF on its RC pin (FC SERIAL6 = RCIN)
# "crsf": the sticks go out as a real receiver on the FC's RC port (normal RC failsafe when they stop);
# "mavlink": RC_CHANNELS_OVERRIDE over the MAVLink link instead
RC_VIA = os.environ.get("MOCAP_RC_VIA", "crsf")
BRIDGE_PORT = 14555
BROADCAST_PORT = 14550
OVERRIDE_HZ = 50
JOY_STALE_S = 0.3
COPTER_MODES = {0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL",
                7: "CIRCLE", 9: "LAND", 16: "POSHOLD", 17: "BRAKE"}
FORCE_DISARM = 21196
VISION_HZ = 50
# EKF origin for flying without GPS (ArduPilot needs one before it navigates on external vision); any fixed
# point works, this is the PTIT lab area
ORIGIN_LAT, ORIGIN_LON, ORIGIN_ALT_M = 20.9808, 105.7875, 10.0
# mocap world (x towards cams A-C, y left, z up) and drone body (x nose, y left, z up) -> NED / FRD
T_FLIP = np.diag([1.0, -1.0, -1.0])


class Joystick:
    def __init__(self):
        self.axes = [0] * 8
        self.buttons = [0] * 8
        self.name = None
        self.last = 0.0          # time of the last event or successful read
        threading.Thread(target=self._run, daemon=True).start()

    @staticmethod
    def _find():
        radios = sorted(p for p in glob.glob("/dev/input/by-id/*RADIOMASTER*-joystick") if "-event-" not in p)
        return radios[0] if radios else (sorted(glob.glob("/dev/input/js*")) or [None])[0]

    def _run(self):
        while True:
            path = self._find()
            if path is None:
                self.name = None
                time.sleep(1)
                continue
            try:
                fd = os.open(path, os.O_RDONLY)
                buf = array.array("B", [0] * 64)
                fcntl.ioctl(fd, 0x80406A13, buf)                 # JSIOCGNAME(64)
                self.name = buf.tobytes().split(b"\0")[0].decode(errors="replace")
                self.last = time.time()
                while True:
                    t, v, typ, num = struct.unpack("IhBB", os.read(fd, 8))
                    if typ & 0x02 and num < len(self.axes):
                        self.axes[num] = v
                    elif typ & 0x01 and num < len(self.buttons):
                        self.buttons[num] = v
                    self.last = time.time()
            except OSError:
                self.name = None
                time.sleep(0.5)

    @property
    def connected(self):
        # EdgeTX sends events only on change; a radio sitting still is still connected while the device exists
        return self.name is not None

    def channels(self):
        # axis -32767..32767 -> 1000..2000 us
        return [int(round(1500 + max(-32767, min(32767, a)) * 500 / 32767)) for a in self.axes]


class DroneLink:
    def __init__(self, emit):
        self.emit = emit                      # socketio emit(event, data)
        self.joy = Joystick()
        # CRSF behaves like a real receiver: on whenever the radio is plugged in (arming still needs the arm
        # switch); MAVLink override only when switched on in the page
        self.override = RC_VIA == "crsf"
        self.kill_channel = int(os.environ.get("MOCAP_KILL_CH", "0"))   # 1-8, 0 = none
        self.ip = None
        self.sysid = _saved_sysid()           # the drone the radio, the commands and the mocap pose go to
        self.switch_to = None                 # set by the page, done in _run (the thread that owns the link)
        self.target = (1, 1)
        self.hb = {"t": 0.0, "armed": False, "mode": "?", "sysid": None}
        self.last_rx = 0.0                    # any packet from the FC (its heartbeat can be rare on a busy port)
        self.rx_count = 0
        self.battery = None
        self.fc_rc = []
        self.fc_local = None                  # LOCAL_POSITION_NED from the EKF, shown back in mocap axes
        self.log = []
        self.killed_at = 0.0
        self.lock = threading.Lock()
        self.conn = None
        self.vision_on = True
        self.vision_t = 0.0
        self.vision_count = 0
        self.vision_rate = 0.0
        self.origin_t = 0.0
        self.rc_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rc_seq = 0
        threading.Thread(target=self._run, daemon=True).start()

    # ---- connection ----
    def _discover(self):
        # the bridge broadcasts the FC's packets to 14550 while no client talked to it
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.settimeout(0.5)
        t_end = time.time() + 3.0
        parsers = {}
        try:
            s.bind(("", BROADCAST_PORT))
            while time.time() < t_end:
                try:
                    data, (ip, _) = s.recvfrom(2048)
                except socket.timeout:
                    continue
                # the FC's own HEARTBEAT (component 1): a bridge also forwards other sysids (a flow sensor
                # on the FC talks as system 1 on every drone)
                mav = parsers.setdefault(ip, mavutil.mavlink.MAVLink(None))
                mav.robust_parsing = True
                for m in mav.parse_buffer(data) or []:
                    if (m.get_type() == "HEARTBEAT" and m.get_srcSystem() == self.sysid and m.get_srcComponent() == 1
                            and m.type != mavutil.mavlink.MAV_TYPE_GCS):
                        return ip
            return None
        except OSError:
            return None
        finally:
            s.close()

    def _connect(self):
        self.ip = self._discover() or DRONE_IPS.get(self.sysid, DRONE_IP)
        self.conn = mavutil.mavlink_connection(f"udpout:{self.ip}:{BRIDGE_PORT}", source_system=255,
                                               source_component=mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER)
        self._log(f"link: talking to ESP32 bridge {self.ip}:{BRIDGE_PORT}")

    def _log(self, msg):
        print(msg, flush=True)
        self.log = (self.log + [time.strftime("%H:%M:%S ") + msg])[-30:]

    # ---- commands from the page ----
    def command(self, data):
        a = data.get("action")
        if a == "override":
            self.override = bool(data.get("on"))
            if not self.override:
                self._release()
            self._log(f"override {'ON' if self.override else 'off'}")
        elif a == "kill":
            self.kill("page")
        elif a == "drone":
            # switching away from a flying drone would cut its radio (RC failsafe): only when disarmed
            n = int(data.get("sysid", 1))
            if self.hb["armed"] and self.last_rx and time.time() - self.last_rx < 3:
                self._log(f"không đổi sang con {n}: con {self.sysid} đang ARMED")
            elif n != self.sysid:
                self.switch_to = n
        elif a == "disarm":
            self._arm(False)
        elif a == "arm":
            self._arm(True)
        elif a == "mode":
            self._mode(data["mode"])
        elif a == "vision":
            self.vision_on = bool(data.get("on"))
            self._log(f"mocap -> FC {'ON' if self.vision_on else 'off'}")
        elif a == "kill_channel":
            self.kill_channel = int(data.get("channel", 0))
            self._log(f"kill channel = {self.kill_channel or 'none'}")

    def kill(self, why):
        self._log(f"KILL ({why})")
        self.killed_at = time.time()
        if RC_VIA != "crsf":
            self.override = False   # CRSF keeps going: the motors are disarmed, and the radio is needed to re-arm
        for _ in range(5):
            self._send_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, FORCE_DISARM)
            time.sleep(0.02)
        self._release()

    def _arm(self, on):
        self._log("arm" if on else "disarm")
        self._send_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1 if on else 0, 0)

    def _mode(self, name):
        num = {v: k for k, v in COPTER_MODES.items()}.get(name)
        if num is None:
            return
        self._log(f"mode {name}")
        self._send_long(mavutil.mavlink.MAV_CMD_DO_SET_MODE, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, num)

    def _send_long(self, cmd, p1=0, p2=0):
        if self.conn is None:
            return
        with self.lock:
            self.conn.mav.command_long_send(*self.target, cmd, 0, p1, p2, 0, 0, 0, 0, 0)

    # ---- mocap pose -> FC (ArduPilot VISO_TYPE = 1, EKF source ExtNav) ----
    def send_vision(self, pos, R, vel, resets):
        # called by the camera loop every frame (100 Hz); sent at VISION_HZ
        now = time.time()
        if not self.vision_on or self.conn is None or now - self.vision_t < 1.0 / VISION_HZ - 0.002:
            return
        self.vision_rate = 0.9 * self.vision_rate + 0.1 / max(now - self.vision_t, 1e-3) if self.vision_t else 0.0
        self.vision_t = now
        p = T_FLIP @ np.asarray(pos, float)
        Rn = T_FLIP @ np.asarray(R, float) @ T_FLIP              # body FRD -> NED
        roll = math.atan2(Rn[2, 1], Rn[2, 2])
        pitch = -math.asin(max(-1.0, min(1.0, Rn[2, 0])))
        yaw = math.atan2(Rn[1, 0], Rn[0, 0])
        usec = int(time.monotonic() * 1e6)
        reset = int(resets) & 0xFF
        with self.lock:
            # covariance 0 = unknown: ArduPilot then uses VISO_POS_M_NSE / VISO_YAW_M_NSE
            self.conn.mav.vision_position_estimate_send(usec, *p, roll, pitch, yaw, [0.0] * 21, reset)
            if vel is not None:
                v = T_FLIP @ np.asarray(vel, float)
                self.conn.mav.vision_speed_estimate_send(usec, *v, [0.0] * 9, reset)
            if now - self.origin_t > 10:
                self.origin_t = now
                self.conn.mav.set_gps_global_origin_send(self.target[0], int(ORIGIN_LAT * 1e7), int(ORIGIN_LON * 1e7),
                                                         int(ORIGIN_ALT_M * 1000), usec)
        self.vision_count += 1

    def _send_rc(self, ch):
        if RC_VIA == "crsf":
            self.rc_seq = (self.rc_seq + 1) & 0xFFFF
            pkt = b"RC" + struct.pack("<HB", self.rc_seq, len(ch)) + struct.pack(f"<{len(ch)}H", *ch)
            try:
                self.rc_sock.sendto(pkt, (self.ip, RC_PORT))
            except OSError:
                pass
        else:
            with self.lock:
                self.conn.mav.rc_channels_override_send(*self.target, *ch, *([65535] * 10))

    def _release(self):
        # 0 = give the channel back to the radio (MAVLink 2), for channels 1-8; 65535 = ignore for 9-18
        if self.conn is None:
            return
        with self.lock:
            self.conn.mav.rc_channels_override_send(*self.target, *([0] * 8), *([65535] * 10))

    # ---- loop ----
    def _run(self):
        self._connect()
        t_hb = t_status = t_ov = 0.0
        while True:
            now = time.time()
            if self.switch_to is not None:
                self.sysid, self.switch_to = self.switch_to, None
                self.hb = {"t": 0.0, "armed": False, "mode": "?", "sysid": None}
                self.last_rx, self.rx_count, self.fc_rc, self.fc_local, self.battery = 0.0, 0, [], None, None
                self.vision_t = 0.0
                self._log(f"tay cầm + mocap chuyển sang con {self.sysid}")
                with open(SELECTED_FILE, "w") as f:
                    f.write(str(self.sysid))
                self._connect()
            if now - t_hb > 1.0:
                with self.lock:
                    self.conn.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                t_hb = now
                if now - self.last_rx > 10 and now - t_status > 1:
                    # nothing heard for 10 s: the ESP32 may have a new address, look again
                    ip = self._discover()
                    if ip and ip != self.ip:
                        self._connect()
            # radio kill switch, checked at every loop
            ch = self.joy.channels()
            if self.kill_channel and self.joy.connected and ch[self.kill_channel - 1] > 1800 and now - self.killed_at > 1.0:
                self.kill(f"radio ch{self.kill_channel}")
            if self.override and now - t_ov >= 1.0 / OVERRIDE_HZ:
                t_ov = now
                if self.joy.connected:
                    self._send_rc(ch)
                    self.joy_lost_logged = False
                elif not getattr(self, "joy_lost_logged", False):
                    # nothing is sent while unplugged: the FC radio failsafe takes over; sending resumes on replug
                    self.joy_lost_logged = True
                    self._log("radio unplugged: RC stopped, FC radio failsafe takes over")
                    if RC_VIA != "crsf":
                        self.override = False
            self._receive()
            if now - t_status > 0.2:
                t_status = now
                self.emit("drone-link", self.status())
            time.sleep(0.004)

    def _receive(self):
        while True:
            try:
                m = self.conn.recv_match(blocking=False)
            except (OSError, ValueError):
                return
            if m is None:
                return
            t = m.get_type()
            if t != "BAD_DATA" and m.get_srcSystem() != 255:
                self.last_rx = time.time()
                self.rx_count += 1
            if (t == "HEARTBEAT" and m.get_srcSystem() == self.sysid and m.get_srcComponent() == 1
                    and m.type != mavutil.mavlink.MAV_TYPE_GCS):
                self.target = (m.get_srcSystem(), m.get_srcComponent())
                armed = bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                if armed != self.hb["armed"]:
                    self._log("FC ARMED" if armed else "FC disarmed")
                self.hb = {"t": time.time(), "armed": armed, "mode": COPTER_MODES.get(m.custom_mode, str(m.custom_mode)),
                           "sysid": m.get_srcSystem()}
            elif t == "SYS_STATUS":
                self.battery = round(m.voltage_battery / 1000, 2) if m.voltage_battery not in (0, 65535) else None
            elif t == "LOCAL_POSITION_NED":
                self.fc_local = [round(m.x, 3), round(-m.y, 3), round(-m.z, 3)]   # NED -> mocap x, y, z
            elif t == "RC_CHANNELS":
                self.fc_rc = [getattr(m, f"chan{i}_raw") for i in range(1, 9)]
            elif t == "STATUSTEXT":
                self._log("FC: " + m.text)

    def status(self):
        now = time.time()
        return {
            "joystick": {"name": self.joy.name, "connected": self.joy.connected, "channels": self.joy.channels()},
            "link": {"ip": self.ip, "hb_age": round(now - self.last_rx, 1) if self.last_rx else None,
                     "heartbeat_age": round(now - self.hb["t"], 1) if self.hb["t"] else None, "rx": self.rx_count},
            "fc": {"armed": self.hb["armed"], "mode": self.hb["mode"], "battery": self.battery, "rc": self.fc_rc,
                   "local": self.fc_local,
                   "sysid": self.hb["sysid"]},
            "vision": {"on": self.vision_on, "hz": round(self.vision_rate, 1), "count": self.vision_count,
                       "age": round(now - self.vision_t, 1) if self.vision_t else None},
            "override": self.override, "rc_via": RC_VIA, "drone": self.sysid, "drones": sorted(DRONE_IPS), "kill_channel": self.kill_channel, "log": self.log[-12:],
        }
