# Tells the bridge (over its USB serial) which WiFi network to join.
# The password is typed here (not echoed) and only sent to the ESP32.
#
#   python3 set_wifi.py [--port /dev/ttyACM0] [--ssid "My network"] [--password-file pass.txt]
# --password-file: the password is read from the first line of that file, which is then deleted (handy when
# the terminal input method swallows characters such as @)
import argparse, getpass, subprocess, time

import serial

parser = argparse.ArgumentParser()
parser.add_argument("--port", default="/dev/ttyACM0")
parser.add_argument("--ssid", help="default: the network this laptop is on")
parser.add_argument("--password-file", help="read the password from this file (first line), then delete it")
args = parser.parse_args()

ssid = args.ssid
if not ssid:
    out = subprocess.run(["nmcli", "-t", "-f", "ACTIVE,SSID", "dev", "wifi"], capture_output=True, text=True).stdout
    ssid = next((l.split(":", 1)[1] for l in out.splitlines() if l.startswith("yes:")), "")
if not args.ssid:
    ssid = input(f"WiFi network [{ssid}]: ").strip() or ssid
if args.password_file:
    import os
    with open(args.password_file) as f:
        password = f.readline().rstrip("\r\n")
    os.remove(args.password_file)
    print(f"password read from {args.password_file} ({len(password)} characters), file deleted")
else:
    password = getpass.getpass(f"Password for {ssid}: ")

s = serial.Serial(args.port, 115200, timeout=0.2)
s.reset_input_buffer()
# tab between SSID and password so the SSID may contain spaces
s.write(f"wifi {ssid}\t{password}\n".encode())
password = None

# the bridge reboots, then prints the network it joined and its IP
log, t0 = b"", time.time()
while time.time() - t0 < 30:
    try:
        log += s.read(4096)
    except serial.SerialException:
        # USB serial drops while the ESP32 reboots
        time.sleep(1)
        try:
            s = serial.Serial(args.port, 115200, timeout=0.2)
        except serial.SerialException:
            pass
        continue
    text = log.decode("utf-8", "replace")
    if "http://" in text and ("WiFi " in text or "AP " in text) and "rebooting" in text:
        if any(l.startswith(("WiFi ", "AP ")) for l in text.split("rebooting", 1)[1].splitlines()):
            break

for line in log.decode("utf-8", "replace").splitlines():
    if line.startswith(("WiFi ", "AP ", "found ")) or "rebooting" in line:
        print(line)
