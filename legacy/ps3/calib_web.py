"""Calibrate thong so trong (intrinsic) tung cam PS3 Eye bang ban co, dieu khien qua web.

Chay: python calib_web.py  -> mo http://localhost:8080 (may tinh) hoac http://<ip may tinh>:8080 (dien thoai)
Ban co mac dinh: 6x4 goc trong, o 37 mm (checkerboard_A4_7x5_37mm.pdf). Doi bang --cols --rows --square.

Quy trinh moi cam: chon cam -> dua ban co vao, khung xanh = nhan duoc -> bam Chup (~20 anh, nhieu goc,
phu ca 4 goc anh) -> bam Tinh -> xem RMS -> bam Luu vao camera-params.json.
Anh luu o calib_images/cam<i>/ (anh goc, chua ve) de tinh lai sau neu can.
"""
import argparse
import json
import os
import shutil
import threading
import time

import cv2 as cv
import numpy as np
from flask import Flask, Response, jsonify, request
from pseyepy import Camera

parser = argparse.ArgumentParser()
parser.add_argument("--cols", type=int, default=6, help="so goc trong theo chieu ngang")
parser.add_argument("--rows", type=int, default=4, help="so goc trong theo chieu doc")
parser.add_argument("--square", type=float, default=37.0, help="canh o vuong (mm)")
parser.add_argument("--params", default=os.path.expanduser(
    "~/RL/mocap/Low-Cost-Mocap/computer_code/api/camera-params.json"))
parser.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "calib_images"))
parser.add_argument("--port", type=int, default=8080)
args = parser.parse_args()

PATTERN = (args.cols, args.rows)
# board corners in mm, z = 0
OBJP = np.zeros((args.cols * args.rows, 3), np.float32)
OBJP[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square

cams = Camera(fps=60, resolution=Camera.RES_SMALL, gain=10, exposure=100)
n = len(cams.exposure)

state = {"cam": 0, "exposure": 100, "gain": 10, "msg": ""}
results = {}  # cam index -> calibration result
lock = threading.Lock()
latest_grey = [None] * n
latest_jpg = None


def cam_dir(i):
    return os.path.join(args.out, f"cam{i}")


def load_corners(i):
    """Detect corners on every saved image of cam i."""
    pts = []
    d = cam_dir(i)
    if not os.path.isdir(d):
        return pts
    for name in sorted(os.listdir(d)):
        if not name.endswith(".png"):
            continue
        grey = cv.imread(os.path.join(d, name), cv.IMREAD_GRAYSCALE)
        ok, corners = cv.findChessboardCornersSB(grey, PATTERN)
        if ok:
            pts.append(corners.reshape(-1, 2))
    return pts


coverage = {i: load_corners(i) for i in range(n)}


def capture_loop():
    applied = (100, 10)
    while True:
        with lock:
            exp, gain = state["exposure"], state["gain"]
        if (exp, gain) != applied:
            cams.exposure = [exp] * n
            cams.gain = [gain] * n
            applied = (exp, gain)
        frames, _ = cams.read()
        for i, f in enumerate(frames):
            latest_grey[i] = cv.cvtColor(f, cv.COLOR_RGB2GRAY)


def detect_loop():
    # board detection is slower than the cameras, so run it on the newest frame ~15 times/s
    global latest_jpg
    while True:
        with lock:
            i = state["cam"]
            msg = state["msg"]
        grey = latest_grey[i]
        if grey is None:
            time.sleep(0.05)
            continue
        ok, corners = cv.findChessboardCornersSB(grey, PATTERN)
        img = cv.cvtColor(grey, cv.COLOR_GRAY2BGR)
        for pts in coverage[i]:
            for x, y in pts:
                cv.circle(img, (int(x), int(y)), 2, (255, 160, 0), -1)
        if ok:
            cv.drawChessboardCorners(img, PATTERN, corners, ok)
        color = (0, 255, 0) if ok else (0, 0, 255)
        cv.rectangle(img, (0, 0), (img.shape[1] - 1, img.shape[0] - 1), color, 3)
        cv.putText(img, f"cam {i}  anh {len(coverage[i])}", (6, 20), cv.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
        if msg:
            cv.putText(img, msg, (6, img.shape[0] - 10), cv.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        big = cv.resize(img, None, fx=2, fy=2, interpolation=cv.INTER_NEAREST)
        good, jpg = cv.imencode(".jpg", big, [cv.IMWRITE_JPEG_QUALITY, 75])
        if good:
            latest_jpg = jpg.tobytes()
        time.sleep(1 / 15)


def calibrate(i):
    pts = coverage[i]
    if len(pts) < 8:
        return {"error": f"can it nhat 8 anh, moi co {len(pts)}"}
    h, w = latest_grey[i].shape
    objpoints = [OBJP] * len(pts)
    imgpoints = [p.reshape(-1, 1, 2).astype(np.float32) for p in pts]
    rms, K, dist, rvecs, tvecs = cv.calibrateCamera(objpoints, imgpoints, (w, h), None, None)
    per_view = []
    for o, p, r, t in zip(objpoints, imgpoints, rvecs, tvecs):
        proj, _ = cv.projectPoints(o, r, t, K, dist)
        per_view.append(float(np.sqrt(np.mean(np.sum((proj - p) ** 2, axis=2)))))
    hfov = float(np.degrees(2 * np.arctan(w / 2 / K[0, 0])))
    return {
        "rms": float(rms), "K": K.tolist(), "dist": dist.ravel().tolist(), "hfov": hfov,
        "per_view": per_view, "images": len(pts),
    }


app = Flask(__name__)

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Calib cam</title>
<style>
body{margin:0;background:#111;color:#eee;font-family:sans-serif}
img{width:100%;max-width:640px;display:block;margin:0 auto}
.c{padding:12px 16px;max-width:640px;margin:0 auto}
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
<button onclick="if(confirm('Ghi K + distortion cua cam nay vao camera-params.json?'))post('/save')">Luu vao camera-params.json</button>
</div>
<label>exposure <span id="ev">100</span></label>
<input type="range" min="0" max="255" value="100" id="exposure">
<label>gain <span id="gv">10</span></label>
<input type="range" min="0" max="63" value="10" id="gain">
<pre id="out"></pre>
</div>
<script>
const N=__N__;
const out=document.getElementById('out');
async function post(url){const r=await fetch(url,{method:'POST'});out.textContent=JSON.stringify(await r.json(),null,1)}
function selCam(i){fetch('/set?cam='+i);document.querySelectorAll('#cams button').forEach((b,j)=>b.classList.toggle('sel',j==i))}
for(let i=0;i<N;i++){const b=document.createElement('button');b.textContent='Cam '+i;b.onclick=()=>selCam(i);document.getElementById('cams').appendChild(b)}
selCam(0);
document.getElementById('shot').onclick=()=>post('/capture');
for (const [id,lab] of [['exposure','ev'],['gain','gv']]){
  const el=document.getElementById(id);
  el.oninput=()=>{document.getElementById(lab).textContent=el.value};
  el.onchange=()=>fetch('/set?'+id+'='+el.value);
}
</script></body></html>"""


@app.route("/")
def index():
    return PAGE.replace("__N__", str(n))


@app.route("/set")
def set_value():
    with lock:
        for k in ("cam", "exposure", "gain"):
            if k in request.args:
                state[k] = int(request.args[k])
        state["msg"] = ""
    return "ok"


@app.route("/capture", methods=["POST"])
def capture():
    i = state["cam"]
    grey = latest_grey[i].copy()
    ok, corners = cv.findChessboardCornersSB(grey, PATTERN)
    if not ok:
        return jsonify({"ok": False, "error": "khong thay ban co, chua luu"})
    os.makedirs(cam_dir(i), exist_ok=True)
    name = time.strftime("%Y%m%d_%H%M%S") + f"_{int(time.time() * 1000) % 1000:03d}.png"
    cv.imwrite(os.path.join(cam_dir(i), name), grey)
    coverage[i].append(corners.reshape(-1, 2))
    with lock:
        state["msg"] = f"da luu {name}"
    return jsonify({"ok": True, "cam": i, "images": len(coverage[i])})


@app.route("/undo", methods=["POST"])
def undo():
    i = state["cam"]
    d = cam_dir(i)
    files = sorted(f for f in os.listdir(d) if f.endswith(".png")) if os.path.isdir(d) else []
    if not files:
        return jsonify({"ok": False, "error": "chua co anh"})
    os.remove(os.path.join(d, files[-1]))
    coverage[i] = load_corners(i)
    return jsonify({"ok": True, "removed": files[-1], "images": len(coverage[i])})


@app.route("/calibrate", methods=["POST"])
def do_calibrate():
    i = state["cam"]
    res = calibrate(i)
    if "error" not in res:
        results[i] = res
        with lock:
            state["msg"] = f"RMS {res['rms']:.3f} px, HFOV {res['hfov']:.1f} deg"
    return jsonify({"cam": i, **res})


@app.route("/save", methods=["POST"])
def save():
    i = state["cam"]
    if i not in results:
        return jsonify({"ok": False, "error": "bam Tinh truoc"})
    with open(args.params) as f:
        params = json.load(f)
    backup = args.params + ".bak"
    if not os.path.exists(backup):
        shutil.copy(args.params, backup)
    K = [row[:] for row in results[i]["K"]]
    # the mocap app pads frames to a square (make_square) before undistorting, which shifts y by the padding
    h, w = latest_grey[i].shape
    K[1][2] += (max(h, w) - h) // 2
    K[0][2] += (max(h, w) - w) // 2
    params[i]["intrinsic_matrix"] = K
    params[i]["distortion_coef"] = results[i]["dist"]
    with open(args.params, "w") as f:
        json.dump(params, f, indent=4)
    return jsonify({"ok": True, "cam": i, "saved_to": args.params, "backup": backup})


@app.route("/stream")
def stream():
    def gen():
        while True:
            if latest_jpg is not None:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + latest_jpg + b"\r\n"
            time.sleep(1 / 15)
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


if __name__ == "__main__":
    print(f"{n} cam, ban co {PATTERN[0]}x{PATTERN[1]} goc trong, o {args.square} mm")
    threading.Thread(target=capture_loop, daemon=True).start()
    threading.Thread(target=detect_loop, daemon=True).start()
    app.run(host="0.0.0.0", port=args.port, threaded=True)
