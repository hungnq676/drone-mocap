# Live view of the drone in the mocap world frame (metres, x y on the floor, z up, floor z = 0).
#   left : 3D view with the cameras, the drone's path, its 3 LEDs and body axes
#          (red = nose, green = left, blue = up)
#   right: top view of the path and height over time
#   text : position, height, velocity, roll / pitch / yaw, frame rate
# Needs the mocap backend with Live Triangulation and Locate Objects started.
#
#   conda run --no-capture-output -n mocap python view_drone_3d.py [--trail 30] [--save path.csv]
import argparse, csv, json, os, threading, time
from collections import deque

import numpy as np
import socketio
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from drone_attitude import attitude

STATE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                     "Low-Cost-Mocap/computer_code/api/mocap-state.json")

parser = argparse.ArgumentParser()
parser.add_argument("--url", default="http://localhost:3001")
parser.add_argument("--trail", type=float, default=30, help="seconds of path to show (0 = all)")
parser.add_argument("--save", help="also write every frame to this CSV")
args = parser.parse_args()


def camera_positions():
    # same chain as the backend: camera frame -> flip x,y -> to_world matrix -> swap y,z
    state = json.load(open(STATE))
    M = np.array(state["to_world_coords_matrix"])
    flip = np.diag([-1, -1, 1])
    out = []
    for pose in state["camera_poses"]:
        R, t = np.array(pose["R"]), np.array(pose["t"])
        w = M @ np.r_[flip @ (-R.T @ t), 1]
        out.append([w[0], w[2], w[1]])
    return np.array(out)


lock = threading.Lock()
path = deque()           # (t, x, y, z)
counts = deque()         # (t, found) for detection rate
latest = {"pos": None, "vel": None, "att": None, "t": 0.0, "t_att": 0.0}
t_start = time.time()
writer = None
if args.save:
    f_csv = open(args.save, "w", newline="")
    writer = csv.writer(f_csv)
    writer.writerow(["t", "x", "y", "z", "vx", "vy", "vz", "roll_deg", "pitch_deg", "yaw_deg", "raw_found"])

sio = socketio.Client()


@sio.on("object-points")
def on_points(d):
    now = time.time()
    with lock:
        counts.append((now, bool(d["objects"])))
        att = None
        if d["objects"]:
            att = attitude(d["object_points"], np.array(d["objects"][0]["pos"]))
            if att:
                latest.update(att=att, t_att=now)
        if d["filtered_objects"] and np.all(np.isfinite(d["filtered_objects"][0]["pos"])):
            k = d["filtered_objects"][0]
            pos, vel = np.array(k["pos"]), np.array(k["vel"])
        elif d["objects"]:
            # Kalman output unusable: show the raw position
            pos, vel = np.array(d["objects"][0]["pos"]), np.full(3, np.nan)
        else:
            return
        latest.update(pos=pos, vel=vel, t=now)
        path.append((now, *pos))
        if writer:
            a = att or {}
            writer.writerow([f"{now - t_start:.3f}", *np.round(pos, 4), *np.round(vel, 3),
                             *(round(a[k], 2) if a else "" for k in ("roll", "pitch", "yaw")), int(bool(d["objects"]))])


sio.connect(args.url)

cams = camera_positions()
fig = plt.figure("Drone in mocap space", figsize=(14, 8))
ax = fig.add_axes([0.0, 0.05, 0.58, 0.85], projection="3d")
ax_top = fig.add_axes([0.64, 0.42, 0.33, 0.5])
ax_z = fig.add_axes([0.64, 0.07, 0.33, 0.25])
info = fig.text(0.01, 0.98, "", family="monospace", va="top", fontsize=11)

r = np.abs(cams[:, :2]).max() + 0.3
zmax = cams[:, 2].max() + 0.2


def draw_static():
    ax.scatter(*cams.T, marker="^", s=80, c="tab:blue")
    for i, c in enumerate(cams):
        ax.text(*c, f" cam{i}", color="tab:blue")
        ax.plot([c[0], c[0]], [c[1], c[1]], [0, c[2]], ":", c="tab:blue", lw=0.8)
    g = np.arange(-np.floor(r), np.floor(r) + 0.01, 0.5)
    for v in g:
        ax.plot([v, v], [g[0], g[-1]], [0, 0], c="0.85", lw=0.6)
        ax.plot([g[0], g[-1]], [v, v], [0, 0], c="0.85", lw=0.6)
    ax.quiver(0, 0, 0, 0.5, 0, 0, color="r")
    ax.quiver(0, 0, 0, 0, 0.5, 0, color="g")
    ax.text(0.55, 0, 0, "+x", color="r")
    ax.text(0, 0.55, 0, "+y", color="g")
    ax.set_xlim(-r, r); ax.set_ylim(-r, r); ax.set_zlim(0, zmax)
    ax.set_box_aspect((2 * r, 2 * r, zmax))
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_zlabel("z (m)")

    ax_top.scatter(cams[:, 0], cams[:, 1], marker="^", s=60, c="tab:blue")
    for i, c in enumerate(cams):
        ax_top.text(c[0], c[1], f" cam{i}", color="tab:blue")
    ax_top.set_xlim(-r, r); ax_top.set_ylim(-r, r); ax_top.set_aspect("equal")
    ax_top.grid(True, lw=0.5); ax_top.set_title("top view (x right, y up)", fontsize=10)
    ax_top.set_xlabel("x (m)"); ax_top.set_ylabel("y (m)")

    ax_z.set_ylabel("height z (m)"); ax_z.set_xlabel("time (s)"); ax_z.grid(True, lw=0.5)


draw_static()
path_line, = ax.plot([], [], [], c="tab:orange", lw=1.5)
shadow_line, = ax.plot([], [], [], c="0.6", lw=1)
drone_dot, = ax.plot([], [], [], "o", c="tab:red", ms=6)
tri_line, = ax.plot([], [], [], "-o", c="k", ms=4, lw=1)
top_line, = ax_top.plot([], [], c="tab:orange", lw=1.2)
top_dot, = ax_top.plot([], [], "o", c="tab:red", ms=7)
top_nose, = ax_top.plot([], [], c="tab:red", lw=2)
z_line, = ax_z.plot([], [], c="tab:orange")
axes_art = []


def update(_):
    now = time.time()
    with lock:
        while args.trail and path and now - path[0][0] > args.trail:
            path.popleft()
        while counts and now - counts[0][0] > 1.0:
            counts.popleft()
        pts = np.array(path) if path else np.zeros((0, 4))
        rate = len(counts)
        found = sum(f for _, f in counts)
        pos, vel, att = latest["pos"], latest["vel"], latest["att"]
        age, att_age = now - latest["t"], now - latest["t_att"]

    path_line.set_data_3d(pts[:, 1], pts[:, 2], pts[:, 3])
    shadow_line.set_data_3d(pts[:, 1], pts[:, 2], np.zeros(len(pts)))
    top_line.set_data(pts[:, 1], pts[:, 2])
    if len(pts):
        ts = pts[:, 0] - t_start
        z_line.set_data(ts, pts[:, 3])
        ax_z.set_xlim(ts[0], max(ts[-1], ts[0] + 1))
        ax_z.set_ylim(min(0, pts[:, 3].min()) - 0.05, max(0.5, pts[:, 3].max() + 0.1))

    while axes_art:
        axes_art.pop().remove()
    if pos is None:
        info.set_text("waiting for drone... (Live Triangulation + Locate Objects on?)")
        return
    drone_dot.set_data_3d([pos[0]], [pos[1]], [pos[2]])
    top_dot.set_data([pos[0]], [pos[1]])

    att_text = "attitude: --- (triangle not seen)"
    if att and att_age < 0.3:
        L = att["leds"]
        tri_line.set_data_3d(*np.vstack([L, L[:1]]).T)
        for vec, col in ((att["nose"], "r"), (att["left"], "g"), (att["up"], "b")):
            axes_art.append(ax.quiver(*pos, *(0.25 * vec), color=col, lw=2))
        top_nose.set_data([pos[0], pos[0] + 0.3 * att["nose"][0]], [pos[1], pos[1] + 0.3 * att["nose"][1]])
        att_text = f"roll {att['roll']:+6.1f}  pitch {att['pitch']:+6.1f}  yaw {att['yaw']:+7.1f} deg"
    else:
        tri_line.set_data_3d([], [], [])

    lost = "   << LOST" if age > 0.3 else ""
    info.set_text(
        f"pos  x {pos[0]:+.3f}  y {pos[1]:+.3f} m   height z {pos[2]:.3f} m{lost}\n"
        f"vel  x {vel[0]:+.2f}  y {vel[1]:+.2f}  z {vel[2]:+.2f} m/s\n"
        f"{att_text}   (yaw = NED like the FC, roll: right wing down +, pitch: nose up +)\n"
        f"frames {rate}/s, drone seen {found}/s, path {len(pts)} points")


anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
plt.show()
sio.disconnect()
if writer:
    f_csv.close()
