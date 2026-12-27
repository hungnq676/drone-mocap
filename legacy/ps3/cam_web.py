"""Xem 4 cam PS3 Eye tren dien thoai qua web (cung mang WiFi voi may tinh).

Chay: python cam_web.py  -> mo http://<ip may tinh>:8080 tren dien thoai
Moi cam: max = do sang diem sang nhat (0-255), xanh = vuot nguong 0.2 cua mocap, do = bi bo.
"""
import threading
import time

import cv2 as cv
import numpy as np
from flask import Flask, Response, request
from pseyepy import Camera

cams = Camera(fps=90, resolution=Camera.RES_SMALL, gain=10, exposure=100)
n = len(cams.exposure)
settings = {"exposure": 100, "gain": 10, "thresh": False, "blur": False}
lock = threading.Lock()
latest_jpg = None


def capture_loop():
    global latest_jpg
    applied = (100, 10)
    while True:
        with lock:
            s = dict(settings)
        if (s["exposure"], s["gain"]) != applied:
            cams.exposure = [s["exposure"]] * n
            cams.gain = [s["gain"]] * n
            applied = (s["exposure"], s["gain"])

        frames, _ = cams.read()
        tiles = []
        for i, f in enumerate(frames):
            grey = cv.cvtColor(f, cv.COLOR_RGB2GRAY)
            if s["blur"]:
                grey = cv.GaussianBlur(grey, (9, 9), 0)
            peak = int(grey.max())
            if s["thresh"]:
                grey = cv.threshold(grey, 255 * 0.2, 255, cv.THRESH_BINARY)[1]
            img = cv.cvtColor(grey, cv.COLOR_GRAY2BGR)
            color = (0, 255, 0) if peak > 51 else (0, 0, 255)
            cv.putText(img, f"cam {i}  max {peak}", (5, 20), cv.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
            tiles.append(img)
        while len(tiles) < 4:
            tiles.append(np.zeros_like(tiles[0]))
        grid = np.vstack([np.hstack(tiles[0:2]), np.hstack(tiles[2:4])])
        ok, jpg = cv.imencode(".jpg", grid, [cv.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            latest_jpg = jpg.tobytes()


app = Flask(__name__)

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>PS3 Eye</title>
<style>
body{margin:0;background:#111;color:#eee;font-family:sans-serif}
img{width:100%;display:block}
.c{padding:12px 16px}
label{display:block;margin:10px 0 2px}
input[type=range]{width:100%}
button{font-size:16px;padding:10px 14px;margin:8px 8px 0 0;border:0;border-radius:6px;background:#333;color:#eee}
button.on{background:#2a7}
</style></head><body>
<img src="/stream">
<div class="c">
<label>exposure <span id="ev">100</span></label>
<input type="range" min="0" max="255" value="100" id="exposure">
<label>gain <span id="gv">10</span></label>
<input type="range" min="0" max="63" value="10" id="gain">
<button id="thresh">Nguong (mocap thay gi)</button>
<button id="blur">Lam mo 9x9</button>
</div>
<script>
function send(k,v){fetch('/set?'+k+'='+v)}
for (const [id,lab] of [['exposure','ev'],['gain','gv']]){
  const el=document.getElementById(id);
  el.oninput=()=>{document.getElementById(lab).textContent=el.value};
  el.onchange=()=>send(id,el.value);
}
for (const id of ['thresh','blur']){
  const b=document.getElementById(id);
  b.onclick=()=>{b.classList.toggle('on');send(id,b.classList.contains('on')?1:0)};
}
</script></body></html>"""


@app.route("/")
def index():
    return PAGE


@app.route("/set")
def set_value():
    with lock:
        for k in ("exposure", "gain"):
            if k in request.args:
                settings[k] = int(request.args[k])
        for k in ("thresh", "blur"):
            if k in request.args:
                settings[k] = request.args[k] == "1"
    return "ok"


@app.route("/stream")
def stream():
    def gen():
        while True:
            if latest_jpg is not None:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + latest_jpg + b"\r\n"
            time.sleep(1 / 30)
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


if __name__ == "__main__":
    threading.Thread(target=capture_loop, daemon=True).start()
    app.run(host="0.0.0.0", port=8080, threaded=True)
