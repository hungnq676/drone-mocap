# Replays raw camera dots recorded by the backend (touch /tmp/mocap_dump while Live
# Triangulation runs, it appends to /tmp/mocap_dump.jsonl) through the stock matcher
# and through drone_locator.py, and says in which frames / places the drone was lost.
#
#   ~/miniconda3/envs/mocap/bin/python replay_dump.py /tmp/mocap_dump.jsonl [--show-lost 20]
import argparse, json, os, sys, time

import numpy as np

API = os.path.join(os.path.dirname(os.path.abspath(__file__)), "Low-Cost-Mocap/computer_code/api")
sys.path.insert(0, API)
import helpers                      # noqa: E402
from drone_locator import DroneLocator   # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("dump", nargs="?", default="/tmp/mocap_dump.jsonl")
parser.add_argument("--show-lost", type=int, default=15, help="print this many lost frames")
args = parser.parse_args()

params = json.load(open(os.path.join(API, "camera-params.json")))
state = json.load(open(os.path.join(API, "mocap-state.json")))
poses = [{"R": np.array(p["R"]), "t": np.array(p["t"])} for p in state["camera_poses"]]
M = np.array(state["to_world_coords_matrix"])


class FakeCameras:
    # the stock matcher only needs the intrinsics from the camera singleton
    camera_params = [{"intrinsic_matrix": np.array(p["intrinsic_matrix"])} for p in params]

    def get_camera_params(self, i):
        return self.camera_params[i]


helpers.Cameras = type("C", (), {"instance": staticmethod(lambda: FakeCameras())})


def to_world(X):
    # same chain as helpers._camera_read: flip x, y -> to_world matrix -> swap y, z
    w = M @ np.r_[np.diag([-1, -1, 1]) @ X, 1]
    w = w[:3] / w[3]
    return np.array([w[0], w[2], w[1]])


def stock(frame):
    image_points = [[list(p) for p in cam] or [[None, None]] for cam in frame]
    imgs = [np.zeros((320, 320, 3), np.uint8) for _ in frame]
    errors, pts, _ = helpers.find_point_correspondance_and_object_points(image_points, poses, imgs)
    pts = np.array([to_world(p) for p in pts]) if len(pts) else np.zeros((0, 3))
    return helpers.locate_objects(pts, errors) if len(pts) else []


Ps = [np.array(p["intrinsic_matrix"]) @ np.c_[q["R"], q["t"]] for p, q in zip(params, poses)]
loc = DroneLocator(Ps, to_world)

frames = [json.loads(l) for l in open(args.dump)]
print(f"{len(frames)} frames, {len(frames[0])} cameras")

old_ok, new_ok, lost, t_old, t_new = 0, 0, [], 0.0, 0.0
track = []
for n, fr in enumerate(frames):
    t0 = time.perf_counter()
    o = stock(fr)
    t1 = time.perf_counter()
    W, errs, ncam, obj = loc.locate(fr)
    t2 = time.perf_counter()
    t_old += t1 - t0
    t_new += t2 - t1
    old_ok += bool(o)
    new_ok += obj is not None
    if obj is not None:
        track.append((n, obj["pos"], obj["heading"]))
        if o and np.linalg.norm(np.array(o[0]["pos"]) - obj["pos"]) > 0.03:
            lost.append((n, "old/new disagree", fr, W, ncam))
    else:
        lost.append((n, "new lost" + (" (old found)" if o else ""), fr, W, ncam))

N = len(frames)
print(f"stock matcher : found {100 * old_ok / N:5.1f}%  {1000 * t_old / N:.1f} ms/frame")
print(f"drone_locator : found {100 * new_ok / N:5.1f}%  {1000 * t_new / N:.1f} ms/frame")

# where was it lost: last known position before each lost stretch
if track:
    P = np.array([p for _, p, _ in track])
    print(f"tracked area x {P[:, 0].min():+.2f}..{P[:, 0].max():+.2f}  y {P[:, 1].min():+.2f}..{P[:, 1].max():+.2f}"
          f"  z {P[:, 2].min():+.2f}..{P[:, 2].max():+.2f} m")
idx = {n: p for n, p, _ in track}
stretches, start = [], None
for n in range(N + 1):
    bad = n < N and n not in idx
    if bad and start is None:
        start = n
    if not bad and start is not None:
        before = idx.get(start - 1)
        stretches.append((start, n - start, before))
        start = None
if stretches:
    print("\nlost stretches (first frame, length, last position before it):")
    for s, length, before in sorted(stretches, key=lambda x: -x[1])[:15]:
        where = f"x {before[0]:+.2f} y {before[1]:+.2f} z {before[2]:+.2f}" if before is not None else "?"
        print(f"  frame {s:5d}  {length:4d} frames  {where}")

print("\nsample of lost frames: dots per camera, 3D points found (cameras seeing each)")
for n, why, fr, W, ncam in lost[:args.show_lost]:
    print(f"  {n:5d} {why:22s} dots {[len(c) for c in fr]}  points {len(W)} ncam {ncam.tolist()}")
    if len(W) >= 2:
        D = np.linalg.norm(W[:, None] - W[None], axis=2)
        print("        pairwise cm", np.round(100 * D[np.triu_indices(len(W), 1)]).astype(int).tolist()[:15])
