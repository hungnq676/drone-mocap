"""Xem 4 cam PS3 Eye cung luc de kiem tra LED IR.

Phim:  t = bat/tat che do nguong (giong mocap: diem sang > 20% thanh trang)
       b = bat/tat lam mo GaussianBlur 9x9 (giong mocap)
       q = thoat
Thanh truot: exposure, gain.
Goc tren moi cam: max = do sang diem sang nhat (0-255), muon LED > ~51 de vuot nguong 0.2
"""
import cv2 as cv
import numpy as np
from pseyepy import Camera

cams = Camera(fps=90, resolution=Camera.RES_SMALL, gain=10, exposure=100)
n = len(cams.exposure)
print(f"{n} cam")

win = "cams"
cv.namedWindow(win, cv.WINDOW_NORMAL)
cv.createTrackbar("exposure", win, 100, 255, lambda v: None)
cv.createTrackbar("gain", win, 10, 63, lambda v: None)
show_thresh = False
blur = False
last = (100, 10)

while True:
    exp = cv.getTrackbarPos("exposure", win)
    gain = cv.getTrackbarPos("gain", win)
    if (exp, gain) != last:
        cams.exposure = [exp] * n
        cams.gain = [gain] * n
        last = (exp, gain)

    frames, _ = cams.read()
    tiles = []
    for i, f in enumerate(frames):
        grey = cv.cvtColor(f, cv.COLOR_RGB2GRAY)
        if blur:
            grey = cv.GaussianBlur(grey, (9, 9), 0)
        peak = int(grey.max())
        if show_thresh:
            grey = cv.threshold(grey, 255 * 0.2, 255, cv.THRESH_BINARY)[1]
        img = cv.cvtColor(grey, cv.COLOR_GRAY2BGR)
        color = (0, 255, 0) if peak > 51 else (0, 0, 255)
        cv.putText(img, f"cam {i}  max {peak}", (5, 20), cv.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        tiles.append(img)
    while len(tiles) < 4:
        tiles.append(np.zeros_like(tiles[0]))
    grid = np.vstack([np.hstack(tiles[0:2]), np.hstack(tiles[2:4])])
    mode = f"thresh={'ON' if show_thresh else 'off'} blur={'ON' if blur else 'off'}"
    cv.putText(grid, mode, (5, grid.shape[0] - 10), cv.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
    cv.imshow(win, grid)

    key = cv.waitKey(1) & 0xFF
    if key == ord("q"):
        break
    elif key == ord("t"):
        show_thresh = not show_thresh
    elif key == ord("b"):
        blur = not blur

cams.end()
cv.destroyAllWindows()
