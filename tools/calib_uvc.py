"""Calibrate thong so trong (intrinsic) tung cam OBSBOT Meet SE bang ban co, dieu khien qua web.

Chay: ~/miniconda3/envs/mocap/bin/python calib_uvc.py  -> mo http://localhost:8080 hoac http://<ip may tinh>:8080
Ban co mac dinh: 6x4 goc trong, o 37 mm (checkerboard_A4_7x5_37mm.pdf). Doi bang --cols --rows --square.

Calib o 1920x1080 du khung (giong che do mocap 1080p@100: 1080p moi fps deu cung goc nhin).
Moi lan chi mo 1 cam (cam dang chon). Focus/zoom khoa, AI auto framing tat, tu phoi sang.

Quy trinh moi cam (A -> D): chon cam -> dua ban co vao, khung xanh = nhan duoc -> bam Chup (~25 anh, nhieu goc,
nhieu khoang cach, phu ca 4 goc anh) -> bam Tinh -> xem RMS (nen < 0.5 px) -> bam Luu.
Anh luu o calib_images_obsbot/<ten cam>/ (anh xam goc) de tinh lai sau neu can.
Ket qua luu o cam_settings/obsbot_intrinsics.json theo ten cam (khong cong +40 nhu ban PS3 Eye).
"""
import argparse
import glob
import json
import os
import re
import subprocess
import sys
import threading
import time

import cv2 as cv
import numpy as np
from flask import Flask, Response, jsonify, request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "cam_settings"))
import obsbot_xu  # noqa: E402
from cam_names import NAMES  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("--cols", type=int, default=6, help="so goc trong theo chieu ngang")
parser.add_argument("--rows", type=int, default=4, help="so goc trong theo chieu doc")
parser.add_argument("--square", type=float, default=37.0, help="canh o vuong (mm), do lai bang thuoc sau khi in")
parser.add_argument("--out", default=os.path.join(HERE, "calib_images_obsbot"))
parser.add_argument("--params", default=os.path.join(HERE, "cam_settings", "obsbot_intrinsics.json"))
parser.add_argument("--port", type=int, default=8080)
args = parser.parse_args()

W, H = 1920, 1080
PREVIEW = 0.5  # tim ban co tren anh 960x540 cho nhanh; luc Chup moi tim lai tren anh du 1920x1080
PATTERN = (args.cols, args.rows)
OBJP = np.zeros((args.cols * args.rows, 3), np.float32)
OBJP[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square
LOCK_CTRLS = ("focus_automatic_continuous=0,zoom_absolute=0,pan_absolute=0,tilt_absolute=0,"
              "backlight_compensation=0,sharpness=0,power_line_frequency=1")

cams = {}  # ten cam -> (cong USB, link by-path)
for p in sorted(glob.glob("/dev/v4l/by-path/*-video-index0")):
    port = re.search(r"usb-0:([\d.]+):", p).group(1)
    cams[NAMES.get(port, "cong" + port)] = (port, p)
names = sorted(cams)

state = {"cam": names[0] if names else None, "exposure": 0, "msg": ""}  # exposure 0 = tu phoi sang
results = {}
lock = threading.Lock()
latest = {"grey": None, "cam": None}
latest_jpg = None


def cam_dir(name):
    return os.path.join(args.out, name)


def load_corners(name):
    pts = []
    for f in sorted(glob.glob(os.path.join(cam_dir(name), "*.png"))):
        ok, corners = cv.findChessboardCornersSB(cv.imread(f, cv.IMREAD_GRAYSCALE), PATTERN)
        if ok:
            pts.append(corners.reshape(-1, 2))
    return pts


coverage = {n: load_corners(n) for n in names}


def open_cam(name):
    port, link = cams[name]
    dev = os.path.realpath(link)
    cap = cv.VideoCapture(dev, cv.CAP_V4L2)
    cap.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv.CAP_PROP_FRAME_HEIGHT, H)
    cap.set(cv.CAP_PROP_FPS, 30)
    subprocess.run(["v4l2-ctl", "-d", dev, "-c", LOCK_CTRLS], check=False)
    return cap, dev


def ai_off(name):
    # lenh XU chi co tac dung khi cam dang stream
    try:
        fd = os.open(cams[name][1], os.O_RDWR)
        obsbot_xu.xu(fd, 6, obsbot_xu.SET_CUR, 60, bytes([0x16, 0x02, 0x00, 0x00]))
        os.close(fd)
    except OSError:
        pass


def capture_loop():
    cur, cap, dev, applied, t_ai = None, None, None, None, 0
    while True:
        with lock:
            want, exp = state["cam"], state["exposure"]
        if want != cur:
            if cap is not None:
                cap.release()
            latest["grey"] = None
            cap, dev = open_cam(want)
            cur, applied = want, None
        if exp != applied:
            if exp == 0:
                subprocess.run(["v4l2-ctl", "-d", dev, "-c", "auto_exposure=0"], check=False)
            else:
                subprocess.run(["v4l2-ctl", "-d", dev, "-c", "auto_exposure=1"], check=False)
                subprocess.run(["v4l2-ctl", "-d", dev, "-c", f"exposure_time_absolute={exp}"], check=False)
            applied = exp
        try:
            ok, f = cap.read()
        except cv.error:
            ok = False
        if not ok:
            time.sleep(0.05)
            continue
        if time.time() - t_ai > 2:
            ai_off(cur)
            t_ai = time.time()
        latest["grey"], latest["cam"] = cv.cvtColor(f, cv.COLOR_BGR2GRAY), cur


def detect_loop():
    global latest_jpg
    while True:
        grey, name = latest["grey"], latest["cam"]
        with lock:
            msg = state["msg"]
        if grey is None or name != state["cam"]:
            time.sleep(0.05)
            continue
        small = cv.resize(grey, None, fx=PREVIEW, fy=PREVIEW, interpolation=cv.INTER_AREA)
        ok, corners = cv.findChessboardCornersSB(small, PATTERN)
        img = cv.cvtColor(small, cv.COLOR_GRAY2BGR)
        for pts in coverage[name]:
            for x, y in pts * PREVIEW:
                cv.circle(img, (int(x), int(y)), 2, (255, 160, 0), -1)
        if ok:
            cv.drawChessboardCorners(img, PATTERN, corners, ok)
        color = (0, 255, 0) if ok else (0, 0, 255)
        cv.rectangle(img, (0, 0), (img.shape[1] - 1, img.shape[0] - 1), color, 4)
        cv.putText(img, f"cam {name}  anh {len(coverage[name])}", (8, 30), cv.FONT_HERSHEY_SIMPLEX, 0.9, color, 2)
        if msg:
            cv.putText(img, msg, (8, img.shape[0] - 12), cv.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        good, jpg = cv.imencode(".jpg", img, [cv.IMWRITE_JPEG_QUALITY, 75])
        if good:
            latest_jpg = jpg.tobytes()
        time.sleep(1 / 15)


def calibrate(name):
    pts = coverage[name]
    if len(pts) < 10:
        return {"error": f"can it nhat 10 anh, moi co {len(pts)}"}
    objpoints = [OBJP] * len(pts)
    imgpoints = [p.reshape(-1, 1, 2).astype(np.float32) for p in pts]
    rms, K, dist, rvecs, tvecs = cv.calibrateCamera(objpoints, imgpoints, (W, H), None, None)
    per_view = []
    for o, p, r, t in zip(objpoints, imgpoints, rvecs, tvecs):
        proj, _ = cv.projectPoints(o, r, t, K, dist)
        per_view.append(round(float(np.sqrt(np.mean(np.sum((proj - p) ** 2, axis=2)))), 3))
    hfov = float(np.degrees(2 * np.arctan(W / 2 / K[0, 0])))
    vfov = float(np.degrees(2 * np.arctan(H / 2 / K[1, 1])))
    return {"rms": float(rms), "K": K.tolist(), "dist": dist.ravel().tolist(), "hfov": hfov, "vfov": vfov,
            "per_view": per_view, "images": len(pts)}


app = Flask(__name__)

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Calib OBSBOT</title>
<style>
body{margin:0;background:#111;color:#eee;font-family:sans-serif}
img{width:100%;max-width:960px;display:block;margin:0 auto}
.c{padding:12px 16px;max-width:960px;margin:0 auto}
button{font-size:17px;padding:12px 14px;margin:6px 6px 0 0;border:0;border-radius:6px;background:#333;color:#eee}
button.sel{background:#2a7}
#shot{background:#c63;font-size:22px;width:100%;margin-top:10px}
label{display:block;margin:10px 0 2px}
input[type=range]{width:100%}
pre{white-space:pre-wrap;background:#222;padding:8px;border-radius:6px;font-size:13px}
</style></head><body>
<img src="/stream">
<div class="c">
<div id="cams"></div>
<button id="shot">CHUP</button>
<div>
<button onclick="post('/undo')">Xoa anh cuoi</button>
<button onclick="post('/calibrate')">Tinh</button>
<button onclick="if(confirm('Luu K + distortion cua cam nay?'))post('/save')">Luu</button>
</div>
<label>exposure x100us (0 = tu dong) <span id="ev">0</span></label>
<input type="range" min="0" max="300" value="0" id="exposure">
<pre id="out"></pre>
</div>
<script>
const NAMES=__NAMES__;
const out=document.getElementById('out');
async function post(url){out.textContent='...';const r=await fetch(url,{method:'POST'});out.textContent=JSON.stringify(await r.json(),null,1)}
function selCam(n){fetch('/set?cam='+n);document.querySelectorAll('#cams button').forEach(b=>b.classList.toggle('sel',b.textContent=='Cam '+n))}
for(const n of NAMES){const b=document.createElement('button');b.textContent='Cam '+n;b.onclick=()=>selCam(n);document.getElementById('cams').appendChild(b)}
selCam(NAMES[0]);
document.getElementById('shot').onclick=()=>post('/capture');
const ex=document.getElementById('exposure');
ex.oninput=()=>{document.getElementById('ev').textContent=ex.value};
ex.onchange=()=>fetch('/set?exposure='+ex.value);
</script></body></html>"""


@app.route("/")
def index():
    return PAGE.replace("__NAMES__", json.dumps(names))


@app.route("/set")
def set_value():
    with lock:
        if request.args.get("cam") in cams:
            state["cam"] = request.args["cam"]
        if "exposure" in request.args:
            state["exposure"] = int(request.args["exposure"])
        state["msg"] = ""
    return "ok"


@app.route("/capture", methods=["POST"])
def capture():
    name = state["cam"]
    if latest["grey"] is None or latest["cam"] != name:
        return jsonify({"ok": False, "error": "cam chua len hinh"})
    grey = latest["grey"].copy()
    ok, corners = cv.findChessboardCornersSB(grey, PATTERN)  # tim lai tren anh du 1920x1080
    if not ok:
        return jsonify({"ok": False, "error": "khong thay ban co tren anh day du, chua luu"})
    os.makedirs(cam_dir(name), exist_ok=True)
    fname = time.strftime("%Y%m%d_%H%M%S") + f"_{int(time.time() * 1000) % 1000:03d}.png"
    cv.imwrite(os.path.join(cam_dir(name), fname), grey)
    coverage[name].append(corners.reshape(-1, 2))
    with lock:
        state["msg"] = f"da luu anh {len(coverage[name])}"
    return jsonify({"ok": True, "cam": name, "images": len(coverage[name])})


@app.route("/undo", methods=["POST"])
def undo():
    name = state["cam"]
    files = sorted(glob.glob(os.path.join(cam_dir(name), "*.png")))
    if not files:
        return jsonify({"ok": False, "error": "chua co anh"})
    os.remove(files[-1])
    coverage[name] = load_corners(name)
    return jsonify({"ok": True, "removed": os.path.basename(files[-1]), "images": len(coverage[name])})


@app.route("/calibrate", methods=["POST"])
def do_calibrate():
    name = state["cam"]
    coverage[name] = load_corners(name)  # tinh tu dung cac anh dang co tren dia (cam D tung bi lech so voi bo nho)
    res = calibrate(name)
    if "error" not in res:
        results[name] = res
        with lock:
            state["msg"] = f"RMS {res['rms']:.3f} px, HFOV {res['hfov']:.1f} VFOV {res['vfov']:.1f} deg"
    return jsonify({"cam": name, **res})


@app.route("/save", methods=["POST"])
def save():
    name = state["cam"]
    if name not in results:
        return jsonify({"ok": False, "error": "bam Tinh truoc"})
    params = json.load(open(args.params)) if os.path.exists(args.params) else {}
    r = results[name]
    params[name] = {"port": cams[name][0], "size": [W, H], "intrinsic_matrix": r["K"], "distortion_coef": r["dist"],
                    "rms": r["rms"], "images": r["images"], "board": [args.cols, args.rows, args.square],
                    "date": time.strftime("%Y-%m-%d %H:%M")}
    with open(args.params, "w") as f:
        json.dump(params, f, indent=2)
    return jsonify({"ok": True, "cam": name, "saved_to": args.params})


@app.route("/stream")
def stream():
    def gen():
        while True:
            if latest_jpg is not None:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + latest_jpg + b"\r\n"
            time.sleep(1 / 15)
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


if __name__ == "__main__":
    print("cam:", {n: cams[n][0] for n in names}, f"| ban co {PATTERN[0]}x{PATTERN[1]} goc trong, o {args.square} mm")
    threading.Thread(target=capture_loop, daemon=True).start()
    threading.Thread(target=detect_loop, daemon=True).start()
    app.run(host="0.0.0.0", port=args.port, threaded=True)
