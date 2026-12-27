"""Luu / nap lai thong so V4L2 cua cac cam UVC, goi cam theo cong USB (by-path) vi /dev/videoN doi so khi cam lai.

  python3 cam_ctl.py save ten.json     # luu thong so moi cam dang cam
  python3 cam_ctl.py load ten.json     # nap lai cho dung cam o dung cong USB
"""
import glob
import json
import os
import re
import subprocess
import sys

# thu tu nap: phai chuyen sang manual truoc thi exposure/focus/white balance moi nhan
ORDER = ["auto_exposure", "focus_automatic_continuous", "white_balance_automatic"]
SKIP = {"zoom_continuous", "pan_speed", "tilt_speed"}  # dieu khien kieu toc do, khong phai trang thai


def cams():
    out = {}
    for p in sorted(glob.glob("/dev/v4l/by-path/*-video-index0")):
        port = re.search(r"usb-0:([\d.]+):", p).group(1)
        out[port] = os.path.realpath(p)
    return out


def read_ctrls(dev):
    txt = subprocess.run(["v4l2-ctl", "-d", dev, "-l"], capture_output=True, text=True).stdout
    return {m.group(1): int(m.group(2)) for m in re.finditer(r"^\s*(\w+) 0x\w+ .*?value=(-?\d+)", txt, re.M)
            if m.group(1) not in SKIP}


def save(path):
    data = {port: {"dev_luc_luu": dev, "ctrls": read_ctrls(dev)} for port, dev in cams().items()}
    with open(path, "w") as f:
        json.dump(data, f, indent=1)
    for port, d in data.items():
        print(f"cong {port} ({d['dev_luc_luu']}): {len(d['ctrls'])} thong so")


def load(path):
    data = json.load(open(path))
    now = cams()
    for port, d in data.items():
        if port not in now:
            print(f"cong {port}: khong thay cam, bo qua")
            continue
        c = d["ctrls"]
        keys = [k for k in ORDER if k in c] + [k for k in c if k not in ORDER]
        for k in keys:
            subprocess.run(["v4l2-ctl", "-d", now[port], "-c", f"{k}={c[k]}"], capture_output=True)
        print(f"cong {port} -> {now[port]}: da nap {len(keys)} thong so")


if __name__ == "__main__":
    {"save": save, "load": load}[sys.argv[1]](sys.argv[2])
