# Read every parameter of an ArduPilot FC and save them as NAME,VALUE lines.
#   python fc_fetch_params.py /dev/ttyACM0 drone1.csv            (USB)
#   python fc_fetch_params.py tcp:192.168.88.244:5760 drone2.csv  (ESP32 bridge)
import os
import sys
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

port, out = sys.argv[1], sys.argv[2]
c = mavutil.mavlink_connection(port, baud=115200, source_system=255)
c.wait_heartbeat(timeout=10)
print("heartbeat from sys", c.target_system)
params, total, t0, last = {}, None, time.time(), time.time()
c.mav.param_request_list_send(c.target_system, c.target_component)
while time.time() - t0 < 120:
    m = c.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
    if m is None:
        if total and len(params) < total and time.time() - last > 2:
            # ask again for the missing indices one by one
            got = {p[1] for p in params.values()}
            for i in range(total):
                if i not in got:
                    c.mav.param_request_read_send(c.target_system, c.target_component, b"", i)
            last = time.time()
        if total and len(params) >= total:
            break
        continue
    name = (m.param_id if isinstance(m.param_id, str) else m.param_id.decode()).strip("\x00")
    params[name] = (m.param_value, m.param_index)
    total, last = m.param_count, time.time()
    if len(params) >= total:
        break
with open(out, "w") as f:
    for n in sorted(params):
        f.write(f"{n},{params[n][0]:.7g}\n")
print(f"saved {len(params)}/{total} params to {out}")
