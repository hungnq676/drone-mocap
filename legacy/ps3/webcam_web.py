"""Stream một webcam USB (vd. OBSBOT Meet SE) ra trình duyệt.

Chạy: python webcam_web.py [--device 0] [--size 1280x720] [--fps 60] [--port 8081] [--host 127.0.0.1]
Mở http://localhost:8081 . Muốn xem trên điện thoại thì thêm --host 0.0.0.0 (ai cùng mạng cũng xem được).
"""
import argparse
import threading
import time

import cv2 as cv
from flask import Flask, Response

parser = argparse.ArgumentParser()
parser.add_argument("--device", type=int, default=0)
parser.add_argument("--size", default="1280x720")
parser.add_argument("--fps", type=int, default=60)
parser.add_argument("--port", type=int, default=8081)
parser.add_argument("--host", default="127.0.0.1")
args = parser.parse_args()
width, height = (int(v) for v in args.size.split("x"))

cap = cv.VideoCapture(args.device, cv.CAP_V4L2)
cap.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*"MJPG"))
cap.set(cv.CAP_PROP_FRAME_WIDTH, width)
cap.set(cv.CAP_PROP_FRAME_HEIGHT, height)
cap.set(cv.CAP_PROP_FPS, args.fps)

latest_jpg = None
fps_measured = 0.0


def capture_loop():
    global latest_jpg, fps_measured
    n, t0 = 0, time.time()
    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.01)
            continue
        n += 1
        if time.time() - t0 >= 1:
            fps_measured, n, t0 = n / (time.time() - t0), 0, time.time()
        cv.putText(frame, f"{frame.shape[1]}x{frame.shape[0]}  {fps_measured:.0f} fps", (10, 30),
                   cv.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        good, jpg = cv.imencode(".jpg", frame, [cv.IMWRITE_JPEG_QUALITY, 80])
        if good:
            latest_jpg = jpg.tobytes()


app = Flask(__name__)


@app.route("/")
def index():
    return ('<!doctype html><meta name="viewport" content="width=device-width,initial-scale=1">'
            '<title>Webcam</title><body style="margin:0;background:#111">'
            '<img src="/stream" style="width:100%;display:block"></body>')


@app.route("/stream")
def stream():
    def gen():
        while True:
            if latest_jpg is not None:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + latest_jpg + b"\r\n"
            time.sleep(1 / 30)
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


if __name__ == "__main__":
    print(f"camera {args.device}: {int(cap.get(cv.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv.CAP_PROP_FRAME_HEIGHT))} @ {cap.get(cv.CAP_PROP_FPS):.0f}")
    threading.Thread(target=capture_loop, daemon=True).start()
    app.run(host=args.host, port=args.port, threaded=True)
