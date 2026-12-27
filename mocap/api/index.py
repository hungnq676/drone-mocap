import pose_calib
import floor_calib
import rigid_body
import drone_link
from helpers import camera_pose_to_serializable, calculate_reprojection_errors, bundle_adjustment, Cameras, triangulate_points
from KalmanFilter import KalmanFilter

from flask import Flask, Response, request
import cv2 as cv
import numpy as np
import json
from scipy import linalg

from flask_socketio import SocketIO, emit
from engineio.payload import Payload
# polling batches every message queued while the connection was down (arm heartbeat 2/s ...): the default
# limit of 16 per request drops them all with "Too many packets in payload"
Payload.max_decode_packets = 500
import copy
import time
import serial
import threading
import os
from ruckig import InputParameter, OutputParameter, Result, Ruckig
from flask_cors import CORS
import json

serialLock = threading.Lock()

class NullSerial:
    # stand-in when the ESP32 sender is not plugged in
    def write(self, data):
        return len(data)

serial_port = os.environ.get("MOCAP_SERIAL", "/dev/ttyUSB0")
try:
    ser = serial.Serial(serial_port, 1000000, write_timeout=1, )
except serial.SerialException as e:
    print(f"Serial {serial_port} not available ({e}), drone commands disabled")
    ser = NullSerial()

app = Flask(__name__)
CORS(app, supports_credentials=True)
# the camera pose step sends every collected point in one message: 7000 points x 4 cameras of 1080p
# floats is over the 1 MB default, and an oversized message is dropped without any error
socketio = SocketIO(app, cors_allowed_origins='*', max_http_buffer_size=100_000_000)

# calibration (camera poses + world matrix) survives page reloads and restarts
state_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mocap-state.json")

def load_state():
    try:
        with open(state_path) as f:
            return json.load(f)
    except (FileNotFoundError, json.JSONDecodeError):
        return {}

def save_state(**values):
    state = load_state()
    state.update(values)
    with open(state_path, "w") as f:
        json.dump(state, f, indent=4)

# radio (USB joystick) -> MAVLink over WiFi -> ESP32 bridge -> ArduCopter (drone_link.py)
link = drone_link.DroneLink(lambda event, data: socketio.emit(event, data))


@socketio.on("link-cmd")
def link_cmd(data):
    link.command(data)


@socketio.on("connect")
@socketio.on("get-saved-state")
def send_saved_state():
    state = load_state()
    if "camera_poses" in state:
        emit("camera-pose", {"camera_poses": state["camera_poses"]})
    if "to_world_coords_matrix" in state:
        emit("to-world-coords-matrix", {"to_world_coords_matrix": state["to_world_coords_matrix"]})

cameras_init = False

num_objects = 2

@app.route("/api/camera-stream")
def camera_stream():
    cameras = Cameras.instance()
    # drone pose -> FC over MAVLink: only the shape of the drone the link talks to (Con N = list row N = sysid N)
    cameras.pose_sink = lambda i, pos, R, vel, resets: link.send_vision(pos, R, vel, resets) if i == link.sysid - 1 else None
    cameras.set_socketio(socketio)
    cameras.set_ser(ser)
    cameras.set_serialLock(serialLock)
    cameras.set_num_objects(num_objects)
    
    def gen(cameras):
        # every camera frame is processed (dots, drone fit, serial to the drone); the preview image is drawn,
        # JPEG-encoded and sent only ~30 times a second (the cameras' previews change at 25 Hz anyway)
        PREVIEW_HZ = 30
        n, t_report, t_preview = 0, time.time(), 0.0
        stats = {"n": 0, "encode": 0.0, "t0": time.time()}
        while True:
            now = time.time()
            render = now - t_preview >= 1.0 / PREVIEW_HZ
            frames = cameras.get_frames(render)
            n += 1
            if n % 10 == 0:
                # mean over the last 10 frames (one frame interval alone swings 70-150 with normal jitter)
                socketio.emit("fps", {"fps": round(10 / (time.time() - t_report))})
                t_report = time.time()
            stats["n"] += 1
            if time.time() - stats["t0"] > 10:
                dt = time.time() - stats["t0"]
                print(f"loop: {stats['n'] / dt:.0f} fps, per frame: processing {1000 * cameras.timing['frame'] / stats['n']:.1f} ms, "
                      f"preview encode {1000 * stats['encode'] / max(stats['n'], 1):.1f} ms", flush=True)
                stats.update(n=0, encode=0.0, t0=time.time())
                cameras.timing["frame"] = 0.0
            if frames is None:
                continue
            t_preview = now
            t1 = time.perf_counter()
            jpeg_frame = cv.imencode('.jpg', frames, [cv.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
            stats["encode"] += time.perf_counter() - t1
            yield (b'--frame\r\n'
                b'Content-Type: image/jpeg\r\n\r\n' + jpeg_frame + b'\r\n')

    return Response(gen(cameras), mimetype='multipart/x-mixed-replace; boundary=frame')

@app.route("/api/trajectory-planning", methods=["POST"])
def trajectory_planning_api():
    data = json.loads(request.data)

    waypoint_groups = [] # grouped by continuious movement (no stopping)
    for waypoint in data["waypoints"]:
        stop_at_waypoint = waypoint[-1]
        if stop_at_waypoint:
            waypoint_groups.append([waypoint[:3*num_objects]])
        else:
            waypoint_groups[-1].append(waypoint[:3*num_objects])
    
    setpoints = []
    for i in range(0, len(waypoint_groups)-1):
        start_pos = waypoint_groups[i][0]
        end_pos = waypoint_groups[i+1][0]
        waypoints = waypoint_groups[i][1:]
        setpoints += plan_trajectory(start_pos, end_pos, waypoints, data["maxVel"], data["maxAccel"], data["maxJerk"], data["timestep"])

    return json.dumps({
        "setpoints": setpoints
    })

def plan_trajectory(start_pos, end_pos, waypoints, max_vel, max_accel, max_jerk, timestep):
    otg = Ruckig(3*num_objects, timestep, len(waypoints))  # DoFs, timestep, number of waypoints
    inp = InputParameter(3*num_objects)
    out = OutputParameter(3*num_objects, len(waypoints))

    inp.current_position = start_pos
    inp.current_velocity = [0,0,0]*num_objects
    inp.current_acceleration = [0,0,0]*num_objects

    inp.target_position = end_pos
    inp.target_velocity = [0,0,0]*num_objects
    inp.target_acceleration = [0,0,0]*num_objects

    inp.intermediate_positions = waypoints

    inp.max_velocity = max_vel*num_objects
    inp.max_acceleration = max_accel*num_objects
    inp.max_jerk = max_jerk*num_objects

    setpoints = []
    res = Result.Working
    while res == Result.Working:
        res = otg.update(inp, out)
        setpoints.append(copy.copy(out.new_position))
        out.pass_to_input(inp)

    return setpoints

@socketio.on("arm-drone")
def arm_drone(data):
    global cameras_init
    if not cameras_init:
        return
    
    Cameras.instance().drone_armed = data["droneArmed"]
    for droneIndex in range(0, num_objects):
        serial_data = {
            "armed": data["droneArmed"][droneIndex],
        }
        with serialLock:
            ser.write(f"{str(droneIndex)}{json.dumps(serial_data)}".encode('utf-8'))
        
        time.sleep(0.01)

@socketio.on("set-drone-pid")
def arm_drone(data):
    serial_data = {
        "pid": [float(x) for x in data["dronePID"]],
    }
    with serialLock:
        ser.write(f"{str(data['droneIndex'])}{json.dumps(serial_data)}".encode('utf-8'))
        time.sleep(0.01)

@socketio.on("set-drone-setpoint")
def arm_drone(data):
    serial_data = {
        "setpoint": [float(x) for x in data["droneSetpoint"]],
    }
    with serialLock:
        ser.write(f"{str(data['droneIndex'])}{json.dumps(serial_data)}".encode('utf-8'))
        time.sleep(0.01)

@socketio.on("set-drone-trim")
def arm_drone(data):
    serial_data = {
        "trim": [int(x) for x in data["droneTrim"]],
    }
    with serialLock:
        ser.write(f"{str(data['droneIndex'])}{json.dumps(serial_data)}".encode('utf-8'))
        time.sleep(0.01)


@socketio.on("acquire-floor")
def acquire_floor(data):
    cameras = Cameras.instance()
    object_points = data["objectPoints"]
    # first point of each frame only, so duplicate/ghost matches don't outweigh the LED
    object_points = np.array([sublist[0] for sublist in object_points if len(sublist) and None not in sublist[0]], dtype=np.float64)

    if len(object_points) < 30:
        print(f"floor: NOT changed, only {len(object_points)} points, hold the LED still on 4+ floor spots")
        return
    if len(object_points) > 3000:
        object_points = object_points[np.random.default_rng(0).choice(len(object_points), 3000, replace=False)]

    # RANSAC plane (ghost points can be a large share), then SVD refit on the inliers
    rng = np.random.default_rng(0)
    best_inliers = object_points[:0]
    for _ in range(300):
        a, b, c = object_points[rng.choice(len(object_points), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        if linalg.norm(normal) < 1e-9:
            continue
        normal = normal / linalg.norm(normal)
        inliers = object_points[np.abs((object_points - a) @ normal) < 0.015]
        if len(inliers) > len(best_inliers):
            best_inliers = inliers
    inliers = best_inliers
    if len(inliers) < 30:
        print("floor: NOT changed, no plane found, hold the LED still on 4+ floor spots")
        return
    centroid = inliers.mean(axis=0)
    _, spread, Vt = linalg.svd(inliers - centroid, full_matrices=False)
    plane_normal = Vt[2]
    spread = spread / np.sqrt(len(inliers))
    if spread[1] < 0.1:
        # points along a line or a single spot can't define a plane
        print(f"floor: NOT changed, floor spots too close together or in a line (spread {np.round(spread, 3).tolist()})")
        return
    if plane_normal[2] < 0:
        plane_normal = -plane_normal
    print(f"floor: {len(inliers)}/{len(object_points)} points on plane, normal {np.round(plane_normal, 3).tolist()}")

    # rotation taking the floor normal to +z, in the coordinates the points were emitted in
    up_normal = np.array([0, 0, 1.0])
    v = np.cross(plane_normal, up_normal)
    s, c = linalg.norm(v), np.dot(plane_normal, up_normal)
    v_x = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    R = np.eye(3) if s < 1e-9 else np.eye(3) + v_x + v_x @ v_x * ((1 - c) / s**2)

    # emitted points are swap_yz(M @ p), so the new matrix is swap_yz . R . swap_yz . M
    swap_yz = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1]], dtype=np.float64)
    R_h = np.eye(4)
    R_h[:3, :3] = R
    current = np.eye(4) if cameras.to_world_coords_matrix is None else np.array(cameras.to_world_coords_matrix, dtype=np.float64)
    cameras.to_world_coords_matrix = swap_yz @ R_h @ swap_yz @ current

    save_state(to_world_coords_matrix=np.array(cameras.to_world_coords_matrix).tolist())
    socketio.emit("to-world-coords-matrix", {"to_world_coords_matrix": cameras.to_world_coords_matrix.tolist()})


@socketio.on("set-origin")
def set_origin(data):
    cameras = Cameras.instance()
    object_point = np.array(data["objectPoint"])
    if data.get("objectPoints"):
        # LED held still at the origin: median of every frame's points is robust to ghost points
        points = np.array([sublist[0] for sublist in data["objectPoints"] if len(sublist) and None not in sublist[0]], dtype=np.float64)
        object_point = np.median(points, axis=0)
        print(f"origin: median of {len(points)} points {np.round(object_point, 3).tolist()}")
    to_world_coords_matrix = np.array(data["toWorldCoordsMatrix"])
    transform_matrix = np.eye(4)

    object_point[1], object_point[2] = object_point[2], object_point[1] # i dont fucking know why
    transform_matrix[:3, 3] = -object_point

    to_world_coords_matrix = transform_matrix @ to_world_coords_matrix
    cameras.to_world_coords_matrix = to_world_coords_matrix

    save_state(to_world_coords_matrix=np.array(cameras.to_world_coords_matrix).tolist())
    socketio.emit("to-world-coords-matrix", {"to_world_coords_matrix": cameras.to_world_coords_matrix.tolist()})

# learn the drones' marker shapes: drone still and level on a box, nose towards +x (rigid_body.py).
# mocap-state.json "drone_models" is a list, one entry per drone ({"id", "name", "markers_body", ...});
# the position in the list is the drone index used by the tracker, the page and the FC links.
learn_job = {"model": None, "info": None, "id": None, "name": None, "markers": 4}


def drone_models():
    models = load_state().get("drone_models") or []
    for k, m in enumerate(models):   # older entries had no id / a generic name
        m.setdefault("id", k + 1)
        if not m.get("name") or m["name"].startswith("drone "):
            m["name"] = f"Con {m['id']}"
        m.setdefault("n_markers", len(m["markers_body"]))
    return models


def drones_summary():
    return [{"id": m["id"], "name": m["name"], "n_markers": m["n_markers"], "date": m.get("date"),
             "info": m.get("info")} for m in drone_models()]


@socketio.on("learn-drone")
def learn_drone(data):
    cameras = Cameras.instance()
    action = data["action"]
    if action == "start":
        cameras.dot_recorder = []
        learn_job.update(model=None, id=data.get("id"), name=data.get("name"), markers=int(data.get("markers", 4)))
        emit("learn-drone", {"status": "recording", "frames": 0, "id": learn_job["id"]})
    elif action == "progress":
        emit("learn-drone", {"status": "recording", "frames": len(cameras.dot_recorder or [])})
    elif action == "stop":
        frames, cameras.dot_recorder = cameras.dot_recorder or [], None
        state = load_state()
        Ks = [cameras.get_camera_params(i)["intrinsic_matrix"] for i in range(cameras.num_cameras)]
        Ps = [np.asarray(K) @ np.c_[np.asarray(p["R"]), np.ravel(p["t"])] for K, p in zip(Ks, state["camera_poses"])]
        to_world = rigid_body.make_to_world(state.get("to_world_coords_matrix", np.eye(4).tolist()))
        try:
            model, info = rigid_body.learn_model(frames, Ps, to_world, learn_job["markers"])
        except ValueError as e:
            socketio.emit("learn-drone", {"status": "error", "error": str(e), "frames": len(frames)})
            return
        for m in drone_models():   # another drone with nearly the same shape: one could be taken for the other
            if m["id"] != learn_job["id"]:
                d = rigid_body.shape_overlap_mm(model, m["markers_body"])
                if d < 15:
                    info["warnings"].append(f"hình gần giống {m['name']} (lệch {d:.0f} mm): mocap có thể nhầm 2 con, "
                                            "nên dời hoặc đổi 1 đèn cho khác hẳn")
        learn_job.update(model=model, info=info)
        socketio.emit("learn-drone", {"status": "result", "info": info, "frames": len(frames), "id": learn_job["id"]})
    elif action == "save" and learn_job["model"] is not None:
        # only this drone's entry is written: the other drones' shapes stay as they are
        models = drone_models()
        target = learn_job["id"]
        entry = {"markers_body": learn_job["model"].tolist(), "n_markers": len(learn_job["model"]),
                 "date": time.strftime("%Y-%m-%d %H:%M"), "info": learn_job["info"]}
        old = next((m for m in models if m["id"] == target), None)
        if old is None:
            target = max([m["id"] for m in models], default=0) + 1
            models.append({"id": target, "name": learn_job["name"] or f"Con {target}", **entry})
        else:
            old.update(entry)
            if learn_job["name"]:
                old["name"] = learn_job["name"]
        save_state(drone_models=models)
        cameras.drone_locator = None   # rebuilt with the new shapes on the next frame
        learn_job["model"] = None
        socketio.emit("learn-drone", {"status": "saved", "id": target})
        print(f"drone shape saved: id {target}")
    elif action == "rename":
        models = drone_models()
        for m in models:
            if m["id"] == data["id"]:
                m["name"] = str(data["name"])[:40]
        save_state(drone_models=models)
        socketio.emit("learn-drone", {"status": "saved", "id": data["id"]})
    elif action == "delete":
        save_state(drone_models=[m for m in drone_models() if m["id"] != data["id"]])
        cameras.drone_locator = None
        socketio.emit("learn-drone", {"status": "saved", "id": None})


@socketio.on("update-camera-settings")
def change_camera_settings(data):
    cameras = Cameras.instance()

    cameras.edit_settings(data["exposure"], data["gain"])
    if data.get("threshold") and cameras.uvc is not None:
        cameras.uvc.set_settings(data["exposure"], data["gain"], data["threshold"])


@app.route("/api/calib-status")
def calib_status():
    # everything the calibration page shows about what is calibrated, when, and how well
    state = load_state()
    settings_dir = os.path.expanduser("~/RL/mocap/cam_settings")
    out = {"intrinsics": {}, "pose": None, "scale": None, "world": None, "sync": None}
    try:
        with open(os.path.join(settings_dir, "obsbot_intrinsics.json")) as f:
            for name, v in sorted(json.load(f).items()):
                out["intrinsics"][name] = {"rms": v.get("rms"), "date": v.get("date"), "images": v.get("images"),
                                           "port": v.get("port")}
    except (FileNotFoundError, json.JSONDecodeError):
        pass
    if "camera_poses" in state:
        out["pose"] = {"stats": state.get("pose_stats"), "points": state.get("pose_points"),
                       "note": state.get("fixC_note")}
    if state.get("scale_note"):
        out["scale"] = {"m_per_unit": state.get("scale_m_per_unit"), "note": state["scale_note"]}
    if state.get("world_note"):
        out["world"] = {"note": state["world_note"]}
    out["drones"] = drones_summary()
    out["drone"] = out["drones"][0] if out["drones"] else None
    sync_path = os.path.join(settings_dir, "obsbot_sync.json")
    if os.path.exists(sync_path):
        with open(sync_path) as f:
            out["sync"] = {"applied": True, **json.load(f)}
    else:
        out["sync"] = {"applied": False, "note": "noi suy theo moc thoi gian, khong bu lech (do 2026-12-25: khong can)"}
    return json.dumps(out)


@app.route("/api/coverage")
def coverage():
    # how many cameras see each point of a grid over the room (world metres), for the 3D view
    state = load_state()
    if "camera_poses" not in state:
        return json.dumps({"points": []})
    with open(os.path.expanduser("~/RL/mocap/cam_settings/obsbot_intrinsics.json")) as f:
        intr = json.load(f)
    names = sorted(intr)
    Ps = [np.asarray(intr[n]["intrinsic_matrix"]) @ np.c_[np.asarray(p["R"]), np.ravel(p["t"])]
          for n, p in zip(names, state["camera_poses"])]
    to_world = rigid_body.make_to_world(state.get("to_world_coords_matrix", np.eye(4).tolist()))
    Pw = rigid_body.world_projections(Ps, to_world)
    cams = np.array([to_world(-np.asarray(p["R"]).T @ np.ravel(p["t"])) for p in state["camera_poses"]])
    step = float(request.args.get("step", 0.2))
    margin = 40  # px from the image edge (lens distortion, dots cut by the border)
    xs = np.arange(cams[:, 0].min(), cams[:, 0].max() + 1e-6, step)
    ys = np.arange(cams[:, 1].min(), cams[:, 1].max() + 1e-6, step)
    zs = np.arange(0.1, cams[:, 2].min() - 0.2, step)
    G = np.stack(np.meshgrid(xs, ys, zs, indexing="ij"), -1).reshape(-1, 3)
    count = np.zeros(len(G), int)
    for P in Pw:
        h = np.c_[G, np.ones(len(G))] @ P.T
        z = h[:, 2]
        u, v = h[:, 0] / z, h[:, 1] / z
        count += (z > 0.2) & (u > margin) & (u < 1920 - margin) & (v > margin) & (v < 1080 - margin)
    keep = count >= 1
    pts = np.c_[np.round(G[keep], 3), count[keep]].tolist()
    return json.dumps({"step": step, "points": pts, "cameras": np.round(cams, 3).tolist(),
                       "summary": {str(k): int((count == k).sum()) for k in range(len(Pw) + 1)}})


# floor / origin / scale from the LED laid on the 4 corners of a known square (floor_calib.py)
corner_job = {"rec": None, "file": None, "state": None}


def _corner_analyze(data):
    try:
        result, new_state = floor_calib.analyze_corners(
            corner_job["rec"], load_state(), float(data.get("side", 1.2)), bool(data.get("rescale")),
            bool(data.get("keepOrigin")), os.path.basename(corner_job["file"]))
    except (ValueError, KeyError, np.linalg.LinAlgError) as e:
        corner_job["state"] = None
        socketio.emit("corner-calib", {"status": "error", "error": str(e), "points": len(corner_job["rec"])})
        return
    corner_job["state"] = new_state
    socketio.emit("corner-calib", {"status": "result", "result": result, "points": len(corner_job["rec"]),
                                   "file": os.path.basename(corner_job["file"])})


@socketio.on("corner-calib")
def corner_calib(data):
    cameras = Cameras.instance()
    action = data["action"]
    if action == "start":
        if not cameras.is_triangulating_points:
            emit("corner-calib", {"status": "error", "error": "Live triangulation is not running"})
            return
        cameras.point_recorder = []
        emit("corner-calib", {"status": "recording"})
    elif action == "progress":
        emit("corner-calib", {"status": "recording", "points": len(cameras.point_recorder or [])})
    elif action == "stop":
        rec, cameras.point_recorder = cameras.point_recorder or [], None
        # points came out as _to_world(p) = swap_yz(M [flip p, 1]); floor_calib wants them with M = identity
        M = np.array(cameras.to_world_coords_matrix if cameras.to_world_coords_matrix is not None else np.eye(4), float)
        rows = []
        for t, x, y, z in rec:
            q = np.linalg.solve(M, [x, z, y, 1.0])
            q = q[:3] / q[3]
            rows.append([t, q[0], q[2], q[1]])
        folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), "floor_rec")
        os.makedirs(folder, exist_ok=True)
        corner_job["file"] = os.path.join(folder, time.strftime("floor_%Y%m%d_%H%M%S.json"))
        with open(corner_job["file"], "w") as f:
            json.dump(rows, f)
        corner_job["rec"] = rows
        _corner_analyze(data)
    elif action == "analyze" and corner_job["rec"] is not None:
        _corner_analyze(data)
    elif action == "save" and corner_job["state"] is not None:
        new_state = corner_job["state"]
        backup = floor_calib.save_state(new_state)
        cameras.to_world_coords_matrix = np.array(new_state["to_world_coords_matrix"])
        if cameras.is_triangulating_points:
            cameras.camera_poses = new_state["camera_poses"]
            cameras.drone_locator = None
        corner_job["state"] = None
        socketio.emit("camera-pose", {"camera_poses": new_state["camera_poses"]})
        socketio.emit("to-world-coords-matrix", {"to_world_coords_matrix": new_state["to_world_coords_matrix"]})
        socketio.emit("corner-calib", {"status": "saved", "backup": backup})
        print(f"floor: saved (backup {backup})")

@socketio.on("capture-points")
def capture_points(data):
    start_or_stop = data["startOrStop"]
    cameras = Cameras.instance()

    if (start_or_stop == "start"):
        cameras.start_capturing_points()
        return
    elif (start_or_stop == "stop"):
        cameras.stop_capturing_points()

@socketio.on("calculate-camera-pose")
def calculate_camera_pose(data):
    cameras = Cameras.instance()
    image_points = data["cameraPoints"]
    # keep every collected point so the poses can be recomputed later without collecting again
    points_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calib_points",
                               time.strftime("points_%Y%m%d_%H%M%S.json"))
    os.makedirs(os.path.dirname(points_path), exist_ok=True)
    with open(points_path, "w") as f:
        json.dump(image_points, f)
    print(f"camera pose: {len(image_points)} frames saved to {points_path}")

    Ks = [cameras.get_camera_params(i)["intrinsic_matrix"] for i in range(cameras.num_cameras)]

    def log(msg):
        print(msg)
        socketio.emit("calib-log", {"msg": msg})

    log(f"camera pose: {len(image_points)} frames received, computing (about a minute)")
    try:
        camera_poses, stats = pose_calib.calibrate(image_points, Ks, log=log)
    except Exception as e:
        log(f"camera pose: FAILED ({e})")
        socketio.emit("pose-result", {"ok": False, "error": str(e)})
        return
    for i, pose in enumerate(camera_poses):
        print(f"  cam {i} t = {np.round(np.ravel(pose['t']), 3).tolist()}")

    camera_poses = camera_pose_to_serializable(camera_poses)
    # new camera frame: floor / origin / scale have to be redone on top of it
    cameras.to_world_coords_matrix = np.eye(4)
    # the new poses are in an arbitrary unit: scale, floor and origin are void until the corner step is redone
    save_state(camera_poses=camera_poses, to_world_coords_matrix=np.eye(4).tolist(), pose_stats=stats,
               pose_points=os.path.basename(points_path), scale_m_per_unit=1.0, scale_note=None, world_note=None,
               fixC_note=None)
    socketio.emit("pose-result", {"ok": True, "stats": stats})
    socketio.emit("camera-pose", {"camera_poses": camera_poses})
    socketio.emit("to-world-coords-matrix", {"to_world_coords_matrix": np.eye(4).tolist()})

@socketio.on("locate-objects")
def start_or_stop_locating_objects(data):
    cameras = Cameras.instance()
    start_or_stop = data["startOrStop"]

    if (start_or_stop == "start"):
        cameras.start_locating_objects()
        return
    elif (start_or_stop == "stop"):
        cameras.stop_locating_objects()

@socketio.on("determine-scale")
def determine_scale(data):
    object_points = data["objectPoints"]
    camera_poses = data["cameraPoses"]
    actual_distance = 0.15
    observed_distances = []

    for object_points_i in object_points:
        if len(object_points_i) != 2:
            continue

        object_points_i = np.array(object_points_i)

        observed_distances.append(np.sqrt(np.sum((object_points_i[0] - object_points_i[1])**2)))

    scale_factor = actual_distance/np.mean(observed_distances)
    for i in range(0, len(camera_poses)):
        camera_poses[i]["t"] = (np.array(camera_poses[i]["t"]) * scale_factor).tolist()

    save_state(camera_poses=camera_poses)
    socketio.emit("camera-pose", {"error": None, "camera_poses": camera_poses})


@socketio.on("triangulate-points")
def live_mocap(data):
    cameras = Cameras.instance()
    start_or_stop = data["startOrStop"]
    camera_poses = data["cameraPoses"]
    cameras.to_world_coords_matrix = data["toWorldCoordsMatrix"]

    if (start_or_stop == "start"):
        cameras.start_trangulating_points(camera_poses)
        return
    elif (start_or_stop == "stop"):
        cameras.stop_trangulating_points()


if __name__ == '__main__':
    # no auto reloader: a reload while the camera processes run hangs, or leaves two sets of camera processes
    socketio.run(app, host="0.0.0.0", port=3001, debug=True, use_reloader=False, allow_unsafe_werkzeug=True)