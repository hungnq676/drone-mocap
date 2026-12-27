# Redo the floor plane from the LED laid on many floor spots spread over the whole flight area.
#
#   python floor_calib.py record 120 [--corners]   # index.py running, cameras streaming; page NOT triangulating
#   python floor_calib.py solve floor_rec/floor_<date>.json [--dry]
#   python floor_calib.py corners floor_rec/floor_<date>.json [--dry] [--scale]
#
# corners: the LED laid on the 4 corners of a square of known side (1.2 m, 2x2 tiles), in order going around.
# The floor is the plane of the 4 corners, the origin their centre, x from corner 1 to corner 2 (as on
# 2026-12-25). The 4 sides and 2 diagonals are compared with the true size; --scale also rescales the
# camera poses to it (index.py must then be restarted). --keep-origin takes only the floor from the corners
# and keeps the old origin (projected onto the new floor) and x heading.
#
# The LED lies still on each spot ~3 s, then is moved to the next one. Still stretches are found in the
# recording and each gives one spot (median position). A plane is fitted through the spots, outlier spots
# (LED lifted, a bump) are dropped. The world frame keeps its origin and x heading: the old origin is
# projected onto the new floor, the old x axis is projected into it, z is the new floor normal. The scale
# and the camera poses are not touched. z = 0 is the LED centre lying on the floor, as before.
import json
import os
import sys
import threading
import time
import urllib.request

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
STATE = os.path.join(HERE, "mocap-state.json")
SERVER = "http://localhost:3001"
SWAP = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)
STILL_MM = 4.0        # LED counts as still when it stays within 4 mm of its 0.5 s median
MIN_STILL_S = 1.0     # a spot needs at least 1 s still
SAME_SPOT_M = 0.05    # still stretches closer than 5 cm are the same spot
OFF_FLOOR_M = 0.015   # spots further than 1.5 cm from the plane are dropped


def record(seconds):
    import socketio
    st = json.load(open(STATE))
    sio, rec = socketio.Client(), []

    def on_points(d):
        if d["object_points"]:
            k = int(np.argmin(d["errors"]))
            rec.append([time.time()] + list(d["object_points"][k]))

    sio.on("object-points", on_points)
    sio.connect(SERVER, transports=["polling"])
    stream = urllib.request.urlopen(SERVER + "/api/camera-stream", timeout=10)  # starts the cameras
    threading.Thread(target=lambda: [stream.read(65536) for _ in iter(int, 1)], daemon=True).start()
    # identity world matrix: the points come out in the camera frame (metres, y/z swapped)
    msg = {"cameraPoses": st["camera_poses"], "toWorldCoordsMatrix": np.eye(4).tolist()}
    sio.emit("triangulate-points", {"startOrStop": "start", **msg})
    what = ("the 4 corners of the square IN ORDER going around (1, 2, 3, 4), 3 s still on each" if "--corners" in sys.argv
            else "8-12 floor spots over the WHOLE flight area (corners, edges, centre), 3 s still on each")
    print(f"recording {seconds:.0f} s: lay the LED on {what}; keep it moving in between", flush=True)
    t0 = time.time()
    try:
        while time.time() - t0 < seconds:
            time.sleep(5)
            print(f"  {time.time() - t0:.0f} s, {len(rec)} points", flush=True)
    finally:
        # stop, and put the saved world matrix back for the web page
        sio.emit("triangulate-points", {"startOrStop": "stop", "cameraPoses": st["camera_poses"],
                                        "toWorldCoordsMatrix": st["to_world_coords_matrix"]})
        time.sleep(0.5)
        sio.disconnect()
    if not rec:
        sys.exit("no points: are the cameras streaming and does the LED show in all of them?")
    os.makedirs(os.path.join(HERE, "floor_rec"), exist_ok=True)
    path = os.path.join(HERE, "floor_rec", time.strftime("floor_%Y%m%d_%H%M%S.json"))
    json.dump(rec, open(path, "w"))
    print("saved", path)
    if "--corners" in sys.argv:
        corners(path, dry=True)
    else:
        solve(path, dry=True)


def find_spots(rec):
    rec = np.asarray(rec, float)
    t, q = rec[:, 0], rec[:, [1, 3, 2]]  # emitted = swap_yz(q): back to q
    still = np.zeros(len(q), bool)
    for i in range(len(q)):
        w = (t > t[i] - 0.25) & (t < t[i] + 0.25)
        if w.sum() >= 10:
            still[i] = np.max(np.linalg.norm(q[w] - np.median(q[w], 0), axis=1)) < STILL_MM / 1000
    spots = []  # [position, seconds still]
    i = 0
    while i < len(q):
        if not still[i]:
            i += 1
            continue
        j = i
        while j + 1 < len(q) and still[j + 1] and t[j + 1] - t[j] < 0.2:
            j += 1
        if t[j] - t[i] >= MIN_STILL_S:
            p = np.median(q[i:j + 1], 0)
            near = [s for s in spots if np.linalg.norm(s[0] - p) < SAME_SPOT_M]
            if near:
                near[0][1] += t[j] - t[i]
            else:
                spots.append([p, t[j] - t[i]])
        i = j + 1
    return np.array([s[0] for s in spots]), [s[1] for s in spots]


def solve(path, dry=False):
    st = json.load(open(STATE))
    spots, dur = find_spots(json.load(open(path)))
    A_old = SWAP @ np.array(st["to_world_coords_matrix"])  # world = A_old [q, 1]
    old_world = (A_old[:3, :3] @ spots.T).T + A_old[:3, 3] if len(spots) else spots
    print(f"{len(spots)} still spots found")
    if len(spots) < 5:
        sys.exit("need at least 5 floor spots: keep the LED still 3 s on each, record again")
    use = np.ones(len(spots), bool)
    for _ in range(5):
        c = spots[use].mean(0)
        n = np.linalg.svd(spots[use] - c)[2][-1]
        res = (spots - c) @ n
        new_use = np.abs(res) < OFF_FLOOR_M
        if (new_use == use).all():
            break
        use = new_use
    if use.sum() < 5:
        sys.exit("fewer than 5 spots lie on one plane: is the floor flat where the LED was laid?")
    # z towards the cameras
    cams = np.array([np.diag([-1, -1, 1]) @ (-np.array(p["R"]).T @ np.ravel(p["t"])) for p in st["camera_poses"]])
    if np.mean((cams - c) @ n) < 0:
        n, res = -n, -res
    span = np.linalg.svd(spots[use] - c)[1] / np.sqrt(use.sum())
    print(f"{'spot':>4} {'x':>7} {'y':>7} {'old z':>7} {'off new floor':>14} {'still':>6}")
    for k, (w, r, s) in enumerate(zip(old_world, res, dur)):
        print(f"{k + 1:>4} {w[0]:7.3f} {w[1]:7.3f} {w[2] * 1000:5.1f}mm {r * 1000:11.1f}mm {s:5.1f}s"
              + ("" if use[k] else "   <- not used (off the plane)"))
    rms = np.sqrt(np.mean(res[use] ** 2)) * 1000
    tilt = np.degrees(np.arccos(np.clip(n @ A_old[2, :3], -1, 1)))
    print(f"plane through {use.sum()} spots, rms {rms:.1f} mm, spread {np.round(span, 2).tolist()} m; "
          f"tilt vs old floor {tilt:.2f} deg")
    if span[1] < 0.5:
        print("WARNING: spots cover a small area; spread them over the whole floor for a good plane")

    R_old = A_old[:3, :3]
    o = -R_old.T @ A_old[:3, 3]            # old origin in q
    o = o - ((o - c) @ n) * n              # onto the new floor
    x = R_old[0] - (R_old[0] @ n) * n
    x /= np.linalg.norm(x)
    Rw = np.array([x, np.cross(n, x), n])
    A = np.eye(4)
    A[:3, :3] = Rw
    A[:3, 3] = -Rw @ o
    new_world = (Rw @ (spots - o).T).T
    print("new z of the used spots (mm):", np.round(new_world[use, 2] * 1000, 1).tolist())
    old_o_new = Rw @ (-R_old.T @ A_old[:3, 3] - o)
    print(f"origin moved {np.linalg.norm(old_o_new) * 1000:.1f} mm (straight down/up onto the new floor)")
    if dry:
        print("(not saved: run  python floor_calib.py solve " + os.path.relpath(path, HERE) + "  to save)")
        return
    backup = os.path.join(HERE, time.strftime("mocap-state.before-floor-%Y%m%d_%H%M%S.json"))
    json.dump(st, open(backup, "w"), indent=4)
    st["to_world_coords_matrix"] = (SWAP @ A).tolist()
    st["world_note"] = ("goc = tam hinh vuong 2x2 gach (chieu xuong san moi); x: goc 1 -> goc 2; z len; "
                        f"san = mat phang {use.sum()} diem trai khap san, rms {rms:.1f} mm "
                        f"({os.path.basename(path)}, {time.strftime('%Y-%m-%d')})")
    json.dump(st, open(STATE, "w"), indent=4)
    print("saved", STATE, "| backup", os.path.basename(backup), "| reload the web page")


def analyze_corners(rec, st, side=1.2, rescale=False, keep_origin=False, source=""):
    # rec: [[t, x, y, z]] points emitted with the identity world matrix; st: mocap state (not modified)
    # returns (result for display, new state) or raises ValueError with a message for the user
    st = json.loads(json.dumps(st))
    spots, dur = find_spots(rec)  # in the order the LED was laid
    if len(spots) != 4:
        raise ValueError(f"Thấy {len(spots)} chỗ đèn đứng yên, cần đúng 4 (4 góc, theo vòng quanh). Ghi lại: để đèn "
                         "yên ~3 s ở mỗi góc, giữa các góc cầm đèn đi liên tục, không dừng; không để chấm sáng lạ "
                         "đứng yên trong vùng cam thấy.")
    # 4 sides then 2 diagonals
    pairs = [(0, 1), (1, 2), (2, 3), (3, 0), (0, 2), (1, 3)]
    true = np.array([side] * 4 + [side * np.sqrt(2)] * 2)
    meas = np.array([np.linalg.norm(spots[i] - spots[j]) for i, j in pairs])
    factor = float(np.mean(true / meas))
    spread = float(np.std(true / meas) / np.mean(true / meas))   # relative: meas can be in any unit
    if rescale:
        spots = spots * factor  # camera A is the origin of q, so scaling every t scales every point
        for p in st["camera_poses"]:
            p["t"] = (np.ravel(p["t"]) * factor).tolist()
        st["scale_m_per_unit"] = st.get("scale_m_per_unit", 1.0) * factor
    c = spots.mean(0)
    n = np.linalg.svd(spots - c)[2][-1]
    cams = np.array([np.diag([-1, -1, 1]) @ (-np.array(p["R"]).T @ np.ravel(p["t"])) for p in st["camera_poses"]])
    if np.mean((cams - c) @ n) < 0:
        n = -n
    A_old = SWAP @ np.array(st["to_world_coords_matrix"])
    tilt = float(np.degrees(np.arccos(np.clip(n @ (A_old[2, :3] / np.linalg.norm(A_old[2, :3])), -1, 1))))
    if keep_origin:
        # only the floor: old origin projected onto the new floor, old x axis projected into it
        o = -np.linalg.solve(A_old[:3, :3], A_old[:3, 3])
        o = o - ((o - c) @ n) * n
        x = A_old[0, :3] - (A_old[0, :3] @ n) * n
    else:
        o = c
        x = spots[1] - spots[0]
        x = x - (x @ n) * n
    x /= np.linalg.norm(x)
    Rw = np.array([x, np.cross(n, x), n])
    A = np.eye(4)
    A[:3, :3] = Rw
    A[:3, 3] = -Rw @ o
    names = sorted(json.load(open(os.path.expanduser("~/RL/mocap/cam_settings/obsbot_intrinsics.json"))))
    result = {
        "still_s": [round(float(d), 1) for d in dur],
        "lengths_mm": [{"pair": f"{i + 1}-{j + 1}", "mm": round(float(m) * 1000, 1),
                        "true_mm": round(float(t) * 1000, 1)} for (i, j), m, t in zip(pairs, meas, true)],
        "scale_error_pct": round((1 / factor - 1) * 100, 2), "scale_spread_pct": round(spread * 100, 2),
        "corners": [np.round(Rw @ (q - o), 4).tolist() for q in spots],
        "cameras": {nm: np.round(Rw @ (q - o), 3).tolist() for nm, q in zip(names, cams)},
        "tilt_deg": round(tilt, 2),
        "origin_moved_mm": round(float(np.linalg.norm(A_old[:3, :3] @ o + A_old[:3, 3])) * 1000, 1),
        "rescale": rescale, "keep_origin": keep_origin, "side_m": side,
    }
    st["to_world_coords_matrix"] = (SWAP @ A).tolist()
    st["world_note"] = (("goc, truc x: giu nhu cu (goc chieu xuong san moi)" if keep_origin else
                         "goc = tam hinh vuong 2x2 gach; x: goc 1 -> goc 2") + "; z len; san = mat phang 4 goc "
                        f"(tam den) ({source}, {time.strftime('%Y-%m-%d')})")
    if rescale:
        st["scale_note"] = (f"hinh vuong {side} m, 4 canh + 2 cheo, lech {spread * 100:.2f}% "
                            f"({source}, {time.strftime('%Y-%m-%d')})")
    return result, st


def save_state(st, tag="floor"):
    backup = os.path.join(HERE, time.strftime(f"mocap-state.before-{tag}-%Y%m%d_%H%M%S.json"))
    json.dump(json.load(open(STATE)), open(backup, "w"), indent=4)
    json.dump(st, open(STATE, "w"), indent=4)
    return os.path.basename(backup)


def corners(path, dry=False, side=1.2, rescale=False, keep_origin=False):
    try:
        r, st = analyze_corners(json.load(open(path)), json.load(open(STATE)), side, rescale, keep_origin,
                                os.path.basename(path))
    except ValueError as e:
        sys.exit(str(e))
    print(f"4 still spots found, still {r['still_s']} s")
    print("lengths (mm): " + ", ".join(f"{d['pair']} {d['mm']}" for d in r["lengths_mm"])
          + f" | true {side * 1000:.0f} / {side * np.sqrt(2) * 1000:.0f}")
    print(f"scale error now {r['scale_error_pct']:+.2f}% (spread {r['scale_spread_pct']:.2f}%)")
    for k, w in enumerate(r["corners"]):
        print(f"corner {k + 1}: {np.round(w, 3).tolist()}  (off the plane {w[2] * 1000:+.1f} mm)")
    for name, w in r["cameras"].items():
        print(f"cam {name}: {np.round(w, 2).tolist()} m")
    print(f"tilt vs old floor {r['tilt_deg']:.2f} deg, origin moved {r['origin_moved_mm']:.1f} mm")
    if dry:
        print("(not saved: run  python floor_calib.py corners " + os.path.relpath(path, HERE)
              + "  to save floor + origin, add --scale to also fix the size)")
        return
    backup = save_state(st)
    print("saved", STATE, "| backup", backup,
          "| restart index.py and reload the page" if rescale else "| reload the web page")


if __name__ == "__main__":
    if sys.argv[1] == "record":
        record(float(sys.argv[2]) if len(sys.argv) > 2 and sys.argv[2][0] != "-" else 120)
    elif sys.argv[1] == "corners":
        side = float(sys.argv[sys.argv.index("--side") + 1]) if "--side" in sys.argv else 1.2
        corners(sys.argv[2], dry="--dry" in sys.argv, side=side, rescale="--scale" in sys.argv,
                keep_origin="--keep-origin" in sys.argv)
    else:
        solve(sys.argv[2], dry="--dry" in sys.argv)
