"""Xem cac cam UVC (OBSBOT Meet SE...) tren dien thoai qua web (cung mang WiFi voi may tinh).

Chay: ~/miniconda3/envs/mocap/bin/python cam_web_uvc.py  -> mo http://<ip may tinh>:8080
      them --view: anh mau, tu phoi sang, 30 fps (de xem cam lap dung huong chua)
      --mode 1080p100 (mac dinh) | 1080p60 | 720p60 | 720p150 (720p150 bi cat khung, chi de so sanh)
Tu tim cam UVC theo cong USB (by-path), doc MJPG (mac dinh 1920x1080@100, du khung).
Exposure/gain dat bang v4l2-ctl (exposure don vi 100 us).
Moi cam: max = do sang diem sang nhat (0-255), xanh = vuot nguong 0.2 cua mocap, do = bi bo.
"""
import argparse
import glob
import os
import re
import subprocess
import sys
import threading
import time

import cv2 as cv
import numpy as np
from flask import Flask, Response, request

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "cam_settings"))
import obsbot_xu  # noqa: E402  tat AI auto framing (OBSBOT tu zoom theo nguoi)
from cam_names import NAMES  # noqa: E402  ten cam A-D theo cong USB

ap = argparse.ArgumentParser()
ap.add_argument("--view", action="store_true", help="anh mau, tu phoi sang, 30 fps")
ap.add_argument("--mode", default="1080p100", choices=["1080p100", "1080p60", "720p60", "720p150"],
                help="720p 120/150 fps cam CAT giua cam bien (goc ~50x30 do), chi 1080p va 720p<=60 la du khung 70x43")
args = ap.parse_args()

W, H, FPS = {"1080p100": (1920, 1080, 100), "1080p60": (1920, 1080, 60),
             "720p60": (1280, 720, 60), "720p150": (1280, 720, 150)}[args.mode]
if args.view:
    W, H, FPS = 1280, 720, 30
sys.setswitchinterval(0.0005)  # mac dinh 5 ms: thread doc cam phai cho lau hon 1 khung (6.7 ms) -> mat khung
TILE_W = 640  # moi o tren luoi web
LOCKED = ("auto_exposure=1,focus_automatic_continuous=0,zoom_absolute=0,pan_absolute=0,tilt_absolute=0,"
          "backlight_compensation=0,white_balance_automatic=0,sharpness=0,power_line_frequency=1,"
          "brightness=50,contrast=50,saturation=50,hue=50,white_balance_temperature=4800,"
          "red_balance=1200,blue_balance=1180")  # mau giong nhau giua cac cam


def find_devices():
    # xep theo cong USB (by-path) chu khong theo videoN: cam lai thi videoN doi so, cong thi khong
    devs = []
    for p in sorted(glob.glob("/dev/v4l/by-path/*-video-index0")):
        devs.append((re.search(r"usb-0:([\d.]+):", p).group(1), p))
    return devs


def v4l2_set(dev, ctrls):
    subprocess.run(["v4l2-ctl", "-d", dev, "-c", ctrls], check=False)


found = find_devices()
print("cams:", [(NAMES.get(p, "?"), p, os.path.realpath(l)) for p, l in found])
ports = [p for p, _ in found]
links = [l for _, l in found]  # link by-path: cam rot ra cam lai van tro dung cam
devices = [os.path.realpath(l) for l in links]
VIEW_CTRLS = "auto_exposure=0,backlight_compensation=9"


def open_cam(i):
    devices[i] = os.path.realpath(links[i])
    cap = cv.VideoCapture(devices[i], cv.CAP_V4L2)
    cap.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv.CAP_PROP_FRAME_HEIGHT, H)
    cap.set(cv.CAP_PROP_FPS, FPS)
    if args.view and not settings["manual"]:
        v4l2_set(devices[i], VIEW_CTRLS)
    else:  # cam cam lai giua chung: dat lai giong het cac cam khac
        v4l2_set(devices[i], LOCKED + f",exposure_time_absolute={settings['exposure']},gain={settings['gain']}")
    return cap


settings = {"exposure": 1, "gain": 1, "thresh": False, "blur": False, "mode": "color" if args.view else "rb",
            "manual": not args.view}  # manual: da keo exposure/gain -> moi cam dung chung 1 bo thong so
caps = [open_cam(i) for i in range(len(links))]
CH = {"b": 0, "g": 1, "r": 2}  # OpenCV xep kenh B-G-R
MODES = ("color", "gray", "r", "g", "b", "rg", "rb", "gb")
lock = threading.Lock()
frames = [None] * len(caps)
fps_meas = [0.0] * len(caps)
peaks = [0] * len(caps)
latest_jpg = None
sweep = {"running": False, "log": []}  # log: [(gain, [max moi cam]), ...]


def sweep_loop(step=4, hold=0.3):
    # keo gain tu 128 xuong 1, moi muc giu `hold` giay roi ghi lai max cua tung cam
    sweep["log"] = []
    for g in list(range(128, 1, -step)) + [1]:
        if not sweep["running"]:
            break
        with lock:
            settings["gain"] = g
        time.sleep(hold)
        sweep["log"].append((g, list(peaks)))
    sweep["running"] = False


def ai_guard():
    # OBSBOT co the bat lai auto framing (cu chi tay, cam lai): 2 s kiem tra 1 lan, bat thi tat
    while True:
        for i, link in enumerate(links):
            try:
                fd = os.open(link, os.O_RDWR)
                st = obsbot_xu.xu(fd, 6, obsbot_xu.GET_CUR, 60)
                # luon gui lenh tat: byte trang thai khong phai luc nao cung bao dung khi cam dang zoom
                obsbot_xu.xu(fd, 6, obsbot_xu.SET_CUR, 60, bytes([0x16, 0x02, 0x00, 0x00]))
                if st[24] or st[28]:
                    print(f"{NAMES.get(ports[i], '?')} (cong {ports[i]}): AI auto framing dang bat -> da tat", flush=True)
                os.close(fd)
            except OSError:
                pass
        time.sleep(2)


def reader(i):
    # moi cam 1 thread de khong cam nao cho cam nao
    n, t0, t_ok = 0, time.time(), time.time()
    while True:
        try:
            ok, f = caps[i].read()
        except cv.error:  # khung JPEG rong/hong (hay gap ngay luc mo cam): bo qua
            ok = False
        if not ok:
            if time.time() - t_ok > 1.5:  # cam bi rot USB: mo lai
                print(f"cong {ports[i]}: mat hinh, mo lai", flush=True)
                frames[i], fps_meas[i] = None, 0.0
                caps[i].release()
                time.sleep(1)
                if os.path.exists(links[i]):
                    caps[i] = open_cam(i)
                t_ok = time.time()
            time.sleep(0.01)
            continue
        t_ok = time.time()
        frames[i] = f
        n += 1
        if time.time() - t0 >= 1:
            fps_meas[i] = n / (time.time() - t0)
            n, t0 = 0, time.time()


def compose_loop():
    global latest_jpg
    applied = (settings["exposure"], settings["gain"]) if args.view else None  # --view: de cam tu phoi sang
    while True:
        with lock:
            s = dict(settings)
        if (s["exposure"], s["gain"]) != applied:
            for dev in devices:
                v4l2_set(dev, f"auto_exposure=1,exposure_time_absolute={s['exposure']},gain={s['gain']}")
            applied = (s["exposure"], s["gain"])

        tiles = []
        for i, f in enumerate(frames):
            if f is None:  # giu cho trong luoi de cac cam khong bi xo vi tri
                img = np.zeros((TILE_W * H // W, TILE_W, 3), np.uint8)
                cv.putText(img, f"{NAMES.get(ports[i], '?')} (cong {ports[i]}): MAT KET NOI", (20, 180), cv.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
                tiles.append(img)
                continue
            if s["mode"] in ("color", "gray"):
                grey = cv.cvtColor(f, cv.COLOR_BGR2GRAY)
            elif len(s["mode"]) == 1:
                grey = f[:, :, CH[s["mode"]]]
            else:  # 2 kenh: lay kenh sang hon cua moi pixel
                grey = cv.max(f[:, :, CH[s["mode"][0]]], f[:, :, CH[s["mode"][1]]])
            if s["blur"]:
                grey = cv.GaussianBlur(grey, (9, 9), 0)
            peak = int(grey.max())
            peaks[i] = peak
            if s["thresh"]:
                grey = cv.threshold(grey, 255 * 0.2, 255, cv.THRESH_BINARY)[1]
            src = f if s["mode"] == "color" and not s["thresh"] else cv.cvtColor(grey, cv.COLOR_GRAY2BGR)
            img = cv.resize(src, (TILE_W, TILE_W * H // W), interpolation=cv.INTER_AREA)
            color = (0, 255, 0) if peak > 51 else (0, 0, 255)
            cv.putText(img, f"{NAMES.get(ports[i], '?')} (cong {ports[i]})  max {peak}  {fps_meas[i]:.0f} fps  gain {s['gain']}", (5, 22),
                       cv.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
            tiles.append(img)
        if not tiles:
            time.sleep(0.05)
            continue
        if len(tiles) > 2:  # 3-4 cam: luoi 2x2, 1-2 cam: 1 hang
            while len(tiles) < 4:
                tiles.append(np.zeros_like(tiles[0]))
            grid = np.vstack([np.hstack(tiles[0:2]), np.hstack(tiles[2:4])])
        else:
            grid = np.hstack(tiles)
        ok, jpg = cv.imencode(".jpg", grid, [cv.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            latest_jpg = jpg.tobytes()
        time.sleep(1 / 30)


app = Flask(__name__)

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>UVC cams</title>
<style>
body{margin:0;background:#111;color:#eee;font-family:sans-serif}
img{width:100%;display:block}
.c{padding:12px 16px}
@media (min-width:900px){
  body{display:flex;align-items:flex-start}
  img{flex:1;min-width:0;max-height:100vh;object-fit:contain}
  .c{width:320px;flex:none;height:100vh;overflow-y:auto;box-sizing:border-box}
}
label{display:block;margin:10px 0 2px}
input[type=range]{width:100%}
button{font-size:16px;padding:10px 14px;margin:8px 8px 0 0;border:0;border-radius:6px;background:#333;color:#eee}
button.on{background:#2a7}
</style></head><body>
<img src="/stream">
<div class="c">
<label>exposure x100us <span id="ev">1</span></label>
<input type="range" min="1" max="60" value="1" id="exposure">
<label>gain <span id="gv">1</span></label>
<input type="range" min="1" max="128" value="1" id="gain">
<button id="thresh">Nguong (mocap thay gi)</button>
<button id="blur">Lam mo 9x9</button>
<label>Kenh mau</label>
<select id="mode" style="font-size:16px;padding:8px;width:100%;background:#333;color:#eee;border:0;border-radius:6px">
<option value="color">Mau binh thuong</option>
<option value="gray">Den trang (xam)</option>
<option value="r">Chi do</option>
<option value="g">Chi xanh la</option>
<option value="b">Chi xanh duong</option>
<option value="rg">Do + xanh la</option>
<option value="rb" selected>Do + xanh duong</option>
<option value="gb">Xanh la + xanh duong</option>
</select>
<br><button id="sweep">Quet gain 128 &rarr; 1</button>
<pre id="log" style="font-size:13px;white-space:pre-wrap"></pre>
</div>
<script>
function send(k,v){fetch('/set?'+k+'='+v)}
const sw=document.getElementById('sweep');
sw.onclick=()=>fetch(sw.classList.contains('on')?'/sweep?stop=1':'/sweep');
setInterval(async()=>{
  const st=await (await fetch('/state')).json();
  sw.classList.toggle('on',st.running);
  sw.textContent=st.running?'Dung quet':'Quet gain 128 → 1';
  document.getElementById('gain').value=st.gain;
  document.getElementById('gv').textContent=st.gain;
  document.getElementById('log').textContent=st.log.map(([g,p])=>'gain '+String(g).padStart(3)+'  max '+p.join(' ')).join('\\n');
},500);
for (const [id,lab] of [['exposure','ev'],['gain','gv']]){
  const el=document.getElementById(id);
  el.oninput=()=>{document.getElementById(lab).textContent=el.value};
  el.onchange=()=>send(id,el.value);
}
const md=document.getElementById('mode');
md.onchange=()=>send('mode',md.value);
for (const id of ['thresh','blur']){
  const b=document.getElementById(id);
  b.onclick=()=>{b.classList.toggle('on');send(id,b.classList.contains('on')?1:0)};
}
</script></body></html>"""


@app.route("/")
def index():
    if settings["mode"] == "color":
        return PAGE.replace('value="rb" selected', 'value="rb"').replace('value="color"', 'value="color" selected')
    return PAGE


@app.route("/set")
def set_value():
    with lock:
        for k in ("exposure", "gain"):
            if k in request.args:
                settings[k] = int(request.args[k])
                settings["manual"] = True
        for k in ("thresh", "blur"):
            if k in request.args:
                settings[k] = request.args[k] == "1"
        if request.args.get("mode") in MODES:
            settings["mode"] = request.args["mode"]
    return "ok"


@app.route("/sweep")
def start_sweep():
    if "stop" in request.args:
        sweep["running"] = False
    elif not sweep["running"]:
        sweep["running"] = True
        threading.Thread(target=sweep_loop, daemon=True).start()
    return "ok"


@app.route("/state")
def state():
    with lock:
        g = settings["gain"]
    return {"running": sweep["running"], "gain": g, "log": sweep["log"], "fps": [round(x, 1) for x in fps_meas]}


@app.route("/stream")
def stream():
    def gen():
        while True:
            if latest_jpg is not None:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + latest_jpg + b"\r\n"
            time.sleep(1 / 30)
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


if __name__ == "__main__":
    for i in range(len(caps)):
        threading.Thread(target=reader, args=(i,), daemon=True).start()
    threading.Thread(target=compose_loop, daemon=True).start()
    threading.Thread(target=ai_guard, daemon=True).start()
    app.run(host="0.0.0.0", port=8080, threaded=True)
