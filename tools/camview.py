import cv2, sys, time

# usage: python3 camview.py [cam_index] [fps]
CAM = int(sys.argv[1]) if len(sys.argv) > 1 else 0
FPS = int(sys.argv[2]) if len(sys.argv) > 2 else 60


def open_cam():
    c = cv2.VideoCapture(CAM, cv2.CAP_V4L2)
    c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    c.set(3, 1280); c.set(4, 720); c.set(5, FPS)
    return c


c = open_cam()
low, exp = False, 5
t0, n, fps = time.time(), 0, 0.0
while True:
    try:
        ok, f = c.read()
    except cv2.error:
        continue  # skip a corrupt/empty MJPEG frame
    if not ok:  # camera stalled: reopen instead of quitting
        print("camera stalled, reopening...")
        c.release(); time.sleep(1); c = open_cam(); low = False
        continue
    n += 1
    if time.time() - t0 > 1:
        fps, n, t0 = n / (time.time() - t0), 0, time.time()
    mode = f"MANUAL exp={exp}" if low else "AUTO"
    cv2.putText(f, f"{fps:.0f} fps | {mode} | e: toggle exp, +/-: exp, q: quit",
                (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    cv2.imshow("OBSBOT", f)
    k = cv2.waitKey(1) & 0xFF
    if k == ord('q'):
        break
    if k == ord('e'):
        low = not low
        c.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1 if low else 3)
        if low:
            c.set(cv2.CAP_PROP_EXPOSURE, exp)
    if low and k in (ord('+'), ord('=')):
        exp = min(exp * 2, 2000); c.set(cv2.CAP_PROP_EXPOSURE, exp)
    if low and k == ord('-'):
        exp = max(exp // 2, 1); c.set(cv2.CAP_PROP_EXPOSURE, exp)
c.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3)
c.release(); cv2.destroyAllWindows()
