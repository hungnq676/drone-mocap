# Download one dataflash log from an ArduPilot FC over MAVLink, asking again for the gaps
# (WiFi through the ESP32 bridge loses packets).
#   python fc_log_download.py --link /dev/ttyACM0 --sysid 2 --log 9 --size 1341496
#   python fc_log_download.py --link tcp:192.168.88.244:5760 --sysid 2 --log 9 --size 1341496
# --head/--tail: only the first HEAD bytes (format messages) and the last TAIL bytes (newest flight).
# Log numbers and sizes: LOG_ENTRY (QGC "Log Download" lists them too).
import argparse
import os
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

ap = argparse.ArgumentParser()
ap.add_argument("--link", default="/dev/ttyACM0")
ap.add_argument("--sysid", type=int, default=1)
ap.add_argument("--log", type=int, required=True)
ap.add_argument("--size", type=int, required=True)
ap.add_argument("--head", type=int)
ap.add_argument("--tail", type=int)
ap.add_argument("--out")
a = ap.parse_args()
SIZE, TS = a.size, a.sysid
out = a.out or f"sys{TS}_log{a.log}.bin"

c = mavutil.mavlink_connection(a.link, source_system=246)
c.mav.heartbeat_send(6, 8, 0, 0, 0)
time.sleep(0.3)
buf = bytearray(SIZE)
have = bytearray(SIZE // 90 + 2)


def wanted(i):
    return a.head is None or i * 90 < a.head or i * 90 >= SIZE - a.tail


def missing():
    return [i for i in range(len(have)) if not have[i] and i * 90 < SIZE and wanted(i)]


if a.head is None:
    c.mav.log_request_data_send(TS, 1, a.log, 0, 0xFFFFFFFF)
else:
    start = (SIZE - a.tail) // 90 * 90
    c.mav.log_request_data_send(TS, 1, a.log, start, SIZE - start)
t0 = last_rx = time.time()
th, rounds = 0.0, 0
while True:
    if time.time() - th > 1:
        c.mav.heartbeat_send(6, 8, 0, 0, 0)
        th = time.time()
    m = c.recv_match(type="LOG_DATA", blocking=True, timeout=0.3)
    if m and m.id == a.log:
        buf[m.ofs:m.ofs + m.count] = bytes(m.data[:m.count])
        have[m.ofs // 90] = 1
        last_rx = time.time()
    if time.time() - last_rx > 1.5:
        miss = missing()
        if not miss:
            break
        rounds += 1
        # ask again for the gaps (contiguous runs)
        runs, s, p = [], miss[0], miss[0]
        for i in miss[1:] + [None]:
            if i is None or i != p + 1:
                runs.append((s, p))
                s = i
            if i is not None:
                p = i
        for lo, hi in runs[:8]:
            c.mav.log_request_data_send(TS, 1, a.log, lo * 90, (hi - lo + 1) * 90)
        last_rx = time.time()
        print(f"gap round {rounds}: {len(miss)} blocks missing", flush=True)
        if rounds > 300:
            break
c.mav.log_request_end_send(TS, 1)
open(out, "wb").write(buf)
print("saved", out, "missing", len(missing()), f"{time.time() - t0:.0f}s")
