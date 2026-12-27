import itertools
import numpy as np
from scipy import linalg, optimize, signal
import cv2 as cv
from scipy.spatial.transform import Rotation
import copy
import json
import os
import time
import numpy as np
import cv2 as cv
from KalmanFilter import KalmanFilter
from Singleton import Singleton
import drone_locator
from drone_locator import DroneLocator
from rigid_body import MultiTracker

# MOCAP_CAMS=ps3 for the old PS3 Eye setup, default: OBSBOT Meet SE (uvc_cams.py)
CAMERA_KIND = os.environ.get("MOCAP_CAMS", "obsbot")
if CAMERA_KIND == "ps3":
    from pseyepy import Camera
else:
    from uvc_cams import UVCCameras

# max distance (px) of a dot from the epipolar line to match it between cameras
EPI_PX = 5.0 if CAMERA_KIND == "ps3" else 15.0

# touch this file to dump raw camera dots to DUMP_FLAG.jsonl (debug)
DUMP_FLAG = "/tmp/mocap_dump"


@Singleton
class Cameras:
    def __init__(self):
        self.uvc = None
        self.preview_scale = 1.0  # preview pixels per camera pixel (epipolar lines are drawn on the preview)
        self.fm_ransac_px = 1.0   # RANSAC threshold of findFundamentalMat in the camera pose step
        if CAMERA_KIND == "ps3":
            dirname = os.path.dirname(__file__)
            filename = os.path.join(dirname, "camera-params.json")
            f = open(filename)
            self.camera_params = json.load(f)

            self.cameras = Camera(fps=90, resolution=Camera.RES_SMALL, gain=10, exposure=100)
            self.num_cameras = len(self.cameras.exposure)
        else:
            # dots come undistorted at 1920x1080; cameras run free (no sync), ~10 ms apart at most
            self.uvc = UVCCameras()
            self.camera_params = self.uvc.camera_params
            self.num_cameras = len(self.camera_params)
            self.preview_scale = 1.0 / 4
            self.fm_ransac_px = 3.0
            # thresholds were tuned in px at 320x240
            drone_locator.EPI_PX = 15.0
            drone_locator.REPROJ_PX = 18.0
        print(self.num_cameras)

        self.is_capturing_points = False

        self.is_triangulating_points = False
        self.camera_poses = None

        self.is_locating_objects = False

        self.to_world_coords_matrix = None
        self.drone_locator = None
        self.point_recorder = None  # list -> best point of every triangulated frame is appended (floor step)
        self.dot_recorder = None    # list -> every camera's undistorted dots of every frame (learn drone shape)
        self.last_emit = 0.0
        self.pose_sink = None       # f(drone index, pos, R, vel, resets): each drone's pose, every frame
        self.timing = {"frame": 0.0}  # seconds spent, reported by index.py every 10 s

        self.drone_armed = []

        self.num_objects = None

        self.kalman_filter = None

        self.socketio = None
        self.ser = None

        self.serialLock = None

        global cameras_init
        cameras_init = True

    def set_socketio(self, socketio):
        self.socketio = socketio
    
    def set_ser(self, ser):
        self.ser = ser

    def set_serialLock(self, serialLock):
        self.serialLock = serialLock

    def set_num_objects(self, num_objects):
        self.num_objects = num_objects
        self.drone_armed = [False for i in range(0, self.num_objects)]
    
    def edit_settings(self, exposure, gain):
        if self.uvc is not None:
            self.uvc.set_settings(exposure, gain)  # exposure in 100 us, gain 1-128
            return
        self.cameras.exposure = [exposure] * self.num_cameras
        self.cameras.gain = [gain] * self.num_cameras

    def _uvc_read(self, render=True):
        # dots: undistorted, interpolated to one common instant (frame_sync); raws: newest frame, for drawing.
        # render=False: no preview image at all (copying, drawing and sending it at 100 Hz cost more than the
        # tracking; the page gets a preview at ~30 Hz)
        dots_all, raws, frames, _ = self.uvc.read(previews=render)
        image_points = []
        for i, (dots, raw) in enumerate(zip(dots_all, raws)):
            for k, (x, y) in enumerate(raw if render else []):
                # preview is the raw (distorted) image, so draw at the raw position
                cx, cy = int(x * self.preview_scale), int(y * self.preview_scale)
                cv.circle(frames[i], (cx, cy), 4, (100, 255, 100), 1)
                if k < len(dots):
                    u, v = dots[k]
                    cv.putText(frames[i], f"({u:.0f}, {v:.0f})", (cx, cy - 8), cv.FONT_HERSHEY_SIMPLEX, 0.3, (100, 255, 100), 1)
            image_points.append([list(p) for p in dots] if dots else [[None, None]])
        for i, name in enumerate(self.uvc.names if render else []):
            cv.putText(frames[i], name, (6, 18), cv.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        return frames, image_points

    def _undistort_maps(self, i, shape):
        # cv.undistort rebuilds these maps on every call; build them once per camera and image size
        key = (i, shape[:2])
        if not hasattr(self, "undistort_maps"):
            self.undistort_maps = {}
        if key not in self.undistort_maps:
            params = self.get_camera_params(i)
            K, D = params["intrinsic_matrix"], params["distortion_coef"]
            self.undistort_maps[key] = cv.initUndistortRectifyMap(K, D, None, K, (shape[1], shape[0]), cv.CV_16SC2)
        return self.undistort_maps[key]

    def _camera_read(self, render=True):
        if self.uvc is not None:
            frames, uvc_points = self._uvc_read(render)
            if self.dot_recorder is not None:
                self.dot_recorder.append([[p for p in cam if p[0] is not None] for cam in uvc_points])
        else:
            frames, uvc_points = self._ps3_read(), None

        if (self.is_capturing_points):
            image_points = []
            for i in range(0, self.num_cameras):
                if uvc_points is None:
                    frames[i], single_camera_image_points = self._find_dot(frames[i])
                else:
                    single_camera_image_points = uvc_points[i]
                image_points.append(single_camera_image_points)
            self._process_points(image_points, frames)

        return frames

    def _ps3_read(self):
        frames, _ = self.cameras.read()

        for i in range(0, self.num_cameras):
            frames[i] = np.rot90(frames[i], k=self.camera_params[i]["rotation"])
            frames[i] = make_square(frames[i])
            frames[i] = cv.remap(frames[i], *self._undistort_maps(i, frames[i].shape), cv.INTER_LINEAR)
            frames[i] = cv.GaussianBlur(frames[i],(9,9),0)
            kernel = np.array([[-2,-1,-1,-1,-2],
                               [-1,1,3,1,-1],
                               [-1,3,4,3,-1],
                               [-1,1,3,1,-1],
                               [-2,-1,-1,-1,-2]])
            frames[i] = cv.filter2D(frames[i], -1, kernel)
            frames[i] = cv.cvtColor(frames[i], cv.COLOR_RGB2BGR)
        return frames

    def _process_points(self, image_points, frames):
        if True:
            if (any(np.all(point[0] != [None,None]) for point in image_points)):
                if self.is_capturing_points and not self.is_triangulating_points:
                    self.socketio.emit("image-points", [x[0] for x in image_points])
                elif self.is_triangulating_points:
                    # debug: dump raw dots per camera while this flag file exists
                    if os.path.exists(DUMP_FLAG):
                        with open(DUMP_FLAG + ".jsonl", "a") as f:
                            f.write(json.dumps([[p for p in cam if p[0] is not None] for cam in image_points]) + "\n")
                    objects = []
                    filtered_objects = []
                    if self.is_locating_objects:
                        # shape-aware matcher: survives two LEDs merging into one dot in a camera
                        object_points, errors, _, objs = self._get_drone_locator().locate(
                            [[p for p in cam if p[0] is not None] for cam in image_points])
                        if objs is not None and not isinstance(objs, list):
                            objs = [dict(objs, droneIndex=0)]   # stock 3-LED triangle locator
                        for obj in objs or []:
                            o = {"pos": obj["pos"], "heading": obj["heading"],
                                 "error": float(np.mean(errors[list(obj["points"])])), "droneIndex": obj["droneIndex"]}
                            # rigid body fit quality, shown on the page
                            o.update({k: obj[k] for k in ("rms", "markers", "obs", "seen") if k in obj})
                            objects.append(o)
                        filtered_objects = self.kalman_filter.predict_location(objects)

                        # drone pose -> FC (MAVLink vision position over WiFi, drone_link.py); the old code sent
                        # JSON over serial to the ESP-NOW sender of the original project
                        for obj in objs or []:
                            if self.pose_sink is not None and "R" in obj:
                                vel = next((f["vel"] for f in filtered_objects if f["droneIndex"] == obj["droneIndex"]), None)
                                self.pose_sink(obj["droneIndex"], obj["pos"], obj["R"], vel, obj.get("resets", 0))

                        for filtered_object in filtered_objects:
                            filtered_object["vel"] = filtered_object["vel"].tolist()
                            filtered_object["pos"] = filtered_object["pos"].tolist()
                    else:
                        if frames is None:
                            frames = [np.zeros((1, 1, 3), np.uint8)] * self.num_cameras
                        errors, object_points, frames = find_point_correspondance_and_object_points(image_points, self.camera_poses, frames)
                        object_points = np.array([self._to_world(p) for p in object_points]).reshape(-1, 3)

                    if self.point_recorder is not None and len(object_points):
                        k = int(np.argmin(errors))
                        self.point_recorder.append([time.time()] + [float(v) for v in object_points[k]])
                    # the page needs ~50 Hz; at 100 Hz the polling transport costs more than the tracking
                    now = time.monotonic()
                    if now - self.last_emit < 0.018:
                        return
                    self.last_emit = now
                    self.socketio.emit("object-points", {
                        "object_points": object_points.tolist(), 
                        "errors": errors.tolist(), 
                        "objects": [{k:(v.tolist() if isinstance(v, np.ndarray) else v) for (k,v) in object.items()} for object in objects], 
                        "filtered_objects": filtered_objects
                    })

    def _to_world(self, object_point):
        # camera frame -> flip x, y -> to_world matrix -> swap y, z (the frame the web page shows)
        p = np.array(self.to_world_coords_matrix) @ np.r_[np.array([-1, -1, 1]) * object_point, 1]
        p = p[:3] / p[3]
        return np.array([p[0], p[2], p[1]])

    def _get_drone_locator(self):
        if self.drone_locator is None:
            Ps = [np.asarray(self.camera_params[i]["intrinsic_matrix"]) @ np.c_[np.asarray(pose["R"]), np.asarray(pose["t"])]
                  for i, pose in enumerate(self.camera_poses)]
            # learned marker shape (index.py "learn-drone") -> rigid body fit; else the stock 3-LED triangle
            models = load_drone_models()
            if models:
                # droneIndex = position in the list (Con 1 = 0, Con 2 = 1, ...)
                self.drone_locator = MultiTracker(Ps, self._to_world, [m["markers_body"] for m in models])
            else:
                self.drone_locator = DroneLocator(Ps, self._to_world)
        return self.drone_locator

    def get_frames(self, render=True):
        # one camera frame: dots, triangulation / drone fit, messages; the preview image only if render
        t0 = time.perf_counter()
        try:
            frames = self._camera_read(render)
        except Exception as e:
            # one bad frame must not end the stream (and with it the tracking and the pose sent to the FC)
            import traceback
            now = time.time()
            if now - getattr(self, "_last_error_print", 0) > 5:
                self._last_error_print = now
                traceback.print_exc()
                print(f"frame skipped: {e}", flush=True)
            return None
        self.timing["frame"] += time.perf_counter() - t0
        if not render or frames is None:
            return None
        return np.hstack(frames)

    def _find_dot(self, img):
        # img = cv.GaussianBlur(img,(5,5),0)
        grey = cv.cvtColor(img, cv.COLOR_RGB2GRAY)
        grey = cv.threshold(grey, 255*0.2, 255, cv.THRESH_BINARY)[1]
        contours,_ = cv.findContours(grey, cv.RETR_TREE, cv.CHAIN_APPROX_SIMPLE)
        img = cv.drawContours(img, contours, -1, (0,255,0), 1)

        image_points = []
        for contour in contours:
            moments = cv.moments(contour)
            if moments["m00"] != 0:
                center_x = int(moments["m10"] / moments["m00"])
                center_y = int(moments["m01"] / moments["m00"])
                cv.putText(img, f'({center_x}, {center_y})', (center_x,center_y - 15), cv.FONT_HERSHEY_SIMPLEX, 0.3, (100,255,100), 1)
                cv.circle(img, (center_x,center_y), 1, (100,255,100), -1)
                image_points.append([center_x, center_y])

        if len(image_points) == 0:
            image_points = [[None, None]]

        return img, image_points

    def start_capturing_points(self):
        self.is_capturing_points = True

    def stop_capturing_points(self):
        self.is_capturing_points = False

    def start_trangulating_points(self, camera_poses):
        # everything the frame loop (another thread) uses must exist before the flags turn it on
        self.camera_poses = camera_poses
        self.drone_locator = None
        self.kalman_filter = KalmanFilter(max(self.num_objects or 2, len(load_drone_models())))
        self.is_capturing_points = True
        self.is_triangulating_points = True

    def stop_trangulating_points(self):
        self.is_capturing_points = False
        self.is_triangulating_points = False
        self.camera_poses = None

    def start_locating_objects(self):
        self.is_locating_objects = True

    def stop_locating_objects(self):
        self.is_locating_objects = False
    
    def get_camera_params(self, camera_num):
        return {
            "intrinsic_matrix": np.array(self.camera_params[camera_num]["intrinsic_matrix"]),
            "distortion_coef": np.array(self.camera_params[camera_num]["distortion_coef"]),
            "rotation": self.camera_params[camera_num]["rotation"]
        }
    
    def set_camera_params(self, camera_num, intrinsic_matrix=None, distortion_coef=None):
        self.undistort_maps = {}
        self.drone_locator = None
        if intrinsic_matrix is not None:
            self.camera_params[camera_num]["intrinsic_matrix"] = intrinsic_matrix
        
        if distortion_coef is not None:
            self.camera_params[camera_num]["distortion_coef"] = distortion_coef


def load_drone_models():
    try:
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "mocap-state.json")) as f:
            return json.load(f).get("drone_models") or []
    except (FileNotFoundError, json.JSONDecodeError):
        return []


def calculate_reprojection_errors(image_points, object_points, camera_poses):
    errors = np.array([])
    for image_points_i, object_point in zip(image_points, object_points):
        error = calculate_reprojection_error(image_points_i, object_point, camera_poses)
        if error is None:
            continue
        errors = np.concatenate([errors, [error]])

    return errors


def calculate_reprojection_error(image_points, object_point, camera_poses):
    cameras = Cameras.instance()

    image_points = np.array(image_points)
    none_indicies = np.where(np.all(image_points == None, axis=1))[0]
    image_points = np.delete(image_points, none_indicies, axis=0)
    camera_poses = np.delete(camera_poses, none_indicies, axis=0)
    camera_indices = np.delete(np.arange(len(camera_poses) + len(none_indicies)), none_indicies)

    if len(image_points) <= 1:
        return None

    image_points_t = image_points.transpose((0,1))

    errors = np.array([])
    for i, camera_pose in enumerate(camera_poses):
        if np.all(image_points[i] == None, axis=0):
            continue
        projected_img_points, _ = cv.projectPoints(
            np.expand_dims(object_point, axis=0).astype(np.float32),
            np.array(camera_pose["R"], dtype=np.float64),
            np.array(camera_pose["t"], dtype=np.float64),
            cameras.get_camera_params(camera_indices[i])["intrinsic_matrix"],
            np.array([])
        )
        projected_img_point = projected_img_points[:,0,:][0]
        errors = np.concatenate([errors, (image_points_t[i]-projected_img_point).flatten() ** 2])
    
    return errors.mean()


def bundle_adjustment(image_points, camera_poses, socketio):
    cameras = Cameras.instance()

    def params_to_camera_poses(params):
        focal_distances = []
        num_cameras = int((params.size-1)/7)+1
        camera_poses = [{
            "R": np.eye(3),
            "t": np.array([0,0,0], dtype=np.float32)
        }]
        focal_distances.append(params[0])
        for i in range(0, num_cameras-1):
            focal_distances.append(params[i*7+1])
            camera_poses.append({
                "R": Rotation.as_matrix(Rotation.from_rotvec(params[i*7 + 2 : i*7 + 3 + 2])),
                "t": params[i*7 + 3 + 2 : i*7 + 6 + 2]
            })

        return camera_poses, focal_distances

    def residual_function(params):
        camera_poses, focal_distances = params_to_camera_poses(params)
        for i in range(0, len(camera_poses)):
            intrinsic = cameras.get_camera_params(i)["intrinsic_matrix"]
            intrinsic[0, 0] = focal_distances[i]
            intrinsic[1, 1] = focal_distances[i]
            # cameras.set_camera_params(i, intrinsic)
        object_points = triangulate_points(image_points, camera_poses)
        errors = calculate_reprojection_errors(image_points, object_points, camera_poses)
        # residual in px (not px^2), kept float64 so the finite-difference jacobian is not swamped by rounding
        errors = np.sqrt(errors)
        socketio.emit("camera-pose", {"camera_poses": camera_pose_to_serializable(camera_poses)})

        return errors

    focal_distance = cameras.get_camera_params(0)["intrinsic_matrix"][0,0]
    init_params = np.array([focal_distance])
    for i, camera_pose in enumerate(camera_poses[1:]):
        rot_vec = Rotation.as_rotvec(Rotation.from_matrix(camera_pose["R"])).flatten()
        focal_distance = cameras.get_camera_params(i)["intrinsic_matrix"][0,0]
        init_params = np.concatenate([init_params, [focal_distance]])
        init_params = np.concatenate([init_params, rot_vec])
        init_params = np.concatenate([init_params, camera_pose["t"].flatten()])

    res = optimize.least_squares(
        residual_function, init_params, verbose=2, loss="cauchy", f_scale=2.0,
        x_scale="jac", ftol=1E-6, xtol=1E-8, max_nfev=100
    )
    return params_to_camera_poses(res.x)[0]
    

def triangulate_point(image_points, camera_poses, camera_indices=None):
    image_points = np.array(image_points)
    cameras = Cameras.instance()
    if camera_indices is None:
        camera_indices = range(len(camera_poses))
    none_indicies = np.where(np.all(image_points == None, axis=1))[0]
    image_points = np.delete(image_points, none_indicies, axis=0)
    camera_poses = np.delete(camera_poses, none_indicies, axis=0)
    # keep each camera's own intrinsics after dropping the cameras that missed the point
    camera_indices = np.delete(np.array(camera_indices), none_indicies)

    if len(image_points) <= 1:
        return [None, None, None]

    Ps = [] # projection matricies

    for camera_i, camera_pose in zip(camera_indices, camera_poses):
        RT = np.c_[camera_pose["R"], camera_pose["t"]]
        P = cameras.get_camera_params(camera_i)["intrinsic_matrix"] @ RT
        Ps.append(P)

    # https://temugeb.github.io/computer_vision/2021/02/06/direct-linear-transorms.html
    def DLT(Ps, image_points):
        A = []

        for P, image_point in zip(Ps, image_points):
            A.append(image_point[1]*P[2,:] - P[1,:])
            A.append(P[0,:] - image_point[0]*P[2,:])
            
        A = np.array(A).reshape((len(Ps)*2,4))
        B = A.transpose() @ A
        U, s, Vh = linalg.svd(B, full_matrices = False)
        object_point = Vh[3,0:3]/Vh[3,3]

        return object_point

    object_point = DLT(Ps, image_points)

    return object_point


def triangulate_points(image_points, camera_poses, camera_indices=None):
    object_points = []
    for image_points_i in image_points:
        object_point = triangulate_point(image_points_i, camera_poses, camera_indices)
        object_points.append(object_point)
    
    return np.array(object_points)


def find_point_correspondance_and_object_points(image_points, camera_poses, frames):
    cameras = Cameras.instance()

    for image_points_i in image_points:
        try:
            image_points_i.remove([None, None])
        except:
            pass

    # [object_points, possible image_point groups, image_point from camera]
    correspondances = [[[i]] for i in image_points[0]]

    Ps = [] # projection matricies
    for i, camera_pose in enumerate(camera_poses):
        RT = np.c_[camera_pose["R"], camera_pose["t"]]
        P = cameras.camera_params[i]["intrinsic_matrix"] @ RT
        Ps.append(P)

    root_image_points = [{"camera": 0, "point": point} for point in image_points[0]]

    for i in range(1, len(camera_poses)):
        epipolar_lines = []
        for root_image_point in root_image_points:
            F = cached_fundamental(Ps[root_image_point["camera"]], Ps[i])
            line = cv.computeCorrespondEpilines(np.array([root_image_point["point"]], dtype=np.float32), 1, F)
            epipolar_lines.append(line[0,0].tolist())
            preview_line = line[0].copy()
            preview_line[:, 2] *= cameras.preview_scale  # a*x + b*y + c = 0 in camera px -> preview px
            frames[i] = drawlines(frames[i], preview_line)

        not_closest_match_image_points = np.array(image_points[i])
        points = np.array(image_points[i])

        for j, [a, b, c] in enumerate(epipolar_lines):
            distances_to_line = np.array([])
            if len(points) != 0:
                distances_to_line = np.abs(a*points[:,0] + b*points[:,1] + c) / np.sqrt(a**2 + b**2)

            possible_matches = points[distances_to_line < EPI_PX].copy()

            # Commenting out this code produces more points, but more garbage points too
            # delete closest match from future consideration
            # if len(points) != 0:
            #     points = np.delete(points, np.argmin(distances_to_line), axis=0)

            # sort possible matches from smallest to largest
            distances_to_line = distances_to_line[distances_to_line < EPI_PX]
            possible_matches_sorter = distances_to_line.argsort()
            possible_matches = possible_matches[possible_matches_sorter]
    
            if len(possible_matches) == 0:
                for possible_group in correspondances[j]:
                    possible_group.append([None, None])
            else:
                not_closest_match_image_points = [row for row in not_closest_match_image_points.tolist() if row != possible_matches.tolist()[0]]
                not_closest_match_image_points = np.array(not_closest_match_image_points)
                
                new_correspondances_j = []
                for possible_match in possible_matches:
                    temp = copy.deepcopy(correspondances[j])
                    for possible_group in temp:
                        possible_group.append(possible_match.tolist())
                    new_correspondances_j += temp
                correspondances[j] = new_correspondances_j

        for not_closest_match_image_point in not_closest_match_image_points:
            root_image_points.append({"camera": i, "point": not_closest_match_image_point})
            temp = [[[None, None]] * i]
            temp[0].append(not_closest_match_image_point.tolist())
            correspondances.append(temp)

    object_points = []
    errors = []
    for image_points in correspondances:
        object_points_i = triangulate_points(image_points, camera_poses)

        if np.all(object_points_i == None):
            continue

        errors_i = calculate_reprojection_errors(image_points, object_points_i, camera_poses)

        object_points.append(object_points_i[np.argmin(errors_i)])
        errors.append(np.min(errors_i))

    return np.array(errors), np.array(object_points), frames


def locate_objects(object_points, errors):
    # LED triangle on the drone: apex LED on top of the body centre, raised 4.2 cm,
    # base LEDs on the two front motors dist2 apart, each dist1 (3D) from the apex
    dist1 = 0.115
    dist2 = 0.186
    tolerance = 0.025

    object_points = np.array(object_points, dtype=np.float64)
    errors = np.array(errors, dtype=np.float64)
    # mirror images of the LEDs in a glossy floor show up below z = 0
    valid = np.where(object_points[:, 2] > -0.03)[0] if len(object_points) else []

    # best-fitting triangle over every choice of 3 points and every choice of apex LED
    best = None
    for apex, front_a, front_b in itertools.permutations(valid, 3):
        if front_a > front_b:
            continue
        d_a = linalg.norm(object_points[apex] - object_points[front_a])
        d_b = linalg.norm(object_points[apex] - object_points[front_b])
        d_ab = linalg.norm(object_points[front_a] - object_points[front_b])
        deltas = np.abs([d_a - dist1, d_b - dist1, d_ab - dist2])
        if np.any(deltas > tolerance):
            continue
        if best is None or deltas.sum() < best[0]:
            best = (deltas.sum(), apex, front_a, front_b)

    objects = []
    if best is not None:
        _, apex, front_a, front_b = best
        front = (object_points[front_a] + object_points[front_b]) / 2
        # apex is only ~5 cm behind the base horizontally, so take the direction from the
        # 18.6 cm base (perpendicular to it) and use the apex just to pick front from back
        base = object_points[front_b] - object_points[front_a]
        forward = np.array([-base[1], base[0], 0.0])
        if np.dot(forward[:2], (front - object_points[apex])[:2]) < 0:
            forward = -forward
        # heading 0 = nose towards +x, full -pi..pi; negated to keep the receiver's yaw sign convention
        heading = -np.arctan2(forward[1], forward[0])

        objects.append({
            # apex sits right above the body centre, so it is the drone position
            "pos": object_points[apex],
            "heading": heading,
            "error": np.mean(errors[[apex, front_a, front_b]]),
            "droneIndex": 0
        })

    return objects


def numpy_fillna(data):
    data = np.array(data, dtype=object)
    # Get lengths of each row of data
    lens = np.array([len(i) for i in data])

    # Mask of valid places in each row
    mask = np.arange(lens.max()) < lens[:,None]

    # Setup output array and put elements from data into masked positions
    out = np.full((mask.shape[0], mask.shape[1], 2), [None, None])
    out[mask] = np.concatenate(data)
    return out
        

def drawlines(img1,lines):
    r,c,_ = img1.shape
    for r in lines:
        color = tuple(np.random.randint(0,255,3).tolist())
        x0,y0 = map(int, [0, -r[2]/r[1] ])
        x1,y1 = map(int, [c, -(r[2]+r[0]*c)/r[1] ])
        img1 = cv.line(img1, (x0,y0), (x1,y1), color,1)
    return img1


def make_square(img):
    x, y, _ = img.shape
    size = max(x, y)
    new_img = np.zeros((size, size, 3), dtype=np.uint8)
    ax,ay = (size - img.shape[1])//2,(size - img.shape[0])//2
    new_img[ay:img.shape[0]+ay,ax:ax+img.shape[1]] = img

    # Pad the new_img array with edge pixel values
    # Apply feathering effect
    feather_pixels = 8
    for i in range(feather_pixels):
        alpha = (i + 1) / feather_pixels
        new_img[ay - i - 1, :] = img[0, :] * (1 - alpha)  # Top edge
        new_img[ay + img.shape[0] + i, :] = img[-1, :] * (1 - alpha)  # Bottom edge


    return new_img


_fundamental_cache = {}

def cached_fundamental(P1, P2):
    # camera poses rarely change, so reuse F for the same pair of projection matrices
    key = (P1.tobytes(), P2.tobytes())
    if key not in _fundamental_cache:
        if len(_fundamental_cache) > 64:
            _fundamental_cache.clear()
        _fundamental_cache[key] = fundamental_from_projections(P1, P2)
    return _fundamental_cache[key]

def fundamental_from_projections(P1, P2):
    # replaces cv.sfm.fundamentalFromProjections (needs OpenCV built with contrib sfm)
    if hasattr(cv, "sfm"):
        return cv.sfm.fundamentalFromProjections(P1, P2)
    C1 = linalg.null_space(P1)[:, 0] # camera 1 center (homogeneous)
    e2 = P2 @ C1 # epipole in image 2
    e2_x = np.array([[0, -e2[2], e2[1]], [e2[2], 0, -e2[0]], [-e2[1], e2[0], 0]])
    F = e2_x @ P2 @ np.linalg.pinv(P1)
    return F / np.linalg.norm(F)

def camera_pose_to_serializable(camera_poses):
    for i in range(0, len(camera_poses)):
        camera_poses[i] = {k: v.tolist() for (k, v) in camera_poses[i].items()}

    return camera_poses

def cartesian_product(x, y):
    return np.array([[x0, y0] for x0 in x for y0 in y])

def add_white_border(image, border_size):
    height, width = image.shape[:2]
    bordered_image = cv.copyMakeBorder(image, border_size, border_size, border_size, border_size, cv.BORDER_CONSTANT, value=[255, 255, 255])
    return bordered_image