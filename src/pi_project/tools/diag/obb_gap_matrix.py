import math
import sys

import numpy as np

sys.path.insert(0, ".")
from app.collision import local_boxes, collision_state
from app.model import Model, load_stl

N = 900


def cloud(model, transforms, link):
    pts = []
    for path in model.mesh_files.get(link, []):
        verts, _ = load_stl(path)
        v = verts.reshape(-1, 3).astype(float)
        step = max(1, len(v) // N)
        v = v[::step]
        t = transforms[link]
        pts.append(v @ t[:3, :3].T + t[:3, 3])
    return np.vstack(pts)


def min_gap(a, b, chunk=200):
    best = 1e9
    for i in range(0, len(a), chunk):
        d = np.linalg.norm(a[i : i + chunk, None, :] - b[None, :, :], axis=2)
        best = min(best, float(d.min()))
    return best


def main():
    model = Model.from_urdf("assets/rebot_rs/urdf/ReBot_Arm_RS.urdf")
    boxes = local_boxes(model)
    print("link2 vs link5 网格最近距离（mm）")
    print("      J4:  -90     -60     -30       0     +30     +60     +90")
    for j3 in (0, 45, 90, 135, 173):
        row = []
        for j4 in (-90, -60, -30, 0, 30, 60, 90):
            pose = {f"joint{i}": 0.0 for i in range(1, 7)}
            pose["joint3"] = math.radians(j3)
            pose["joint4"] = math.radians(j4)
            pose["gripper_joint1"] = 0.02
            pose["gripper_joint2"] = 0.02
            tr = model.forward_kinematics(pose)
            row.append(min_gap(cloud(model, tr, "link2"), cloud(model, tr, "link5")) * 1000)
        print(f"J3={j3:4.0f}: " + "  ".join(f"{v:6.1f}" for v in row))

    print("\n同样姿态下 OBB 是否判碰（1=碰）")
    for j3 in (0, 90, 173):
        row = []
        for j4 in (-90, -60, -30, 0, 30, 60, 90):
            pose = {f"joint{i}": 0.0 for i in range(1, 7)}
            pose["joint3"] = math.radians(j3)
            pose["joint4"] = math.radians(j4)
            pose["gripper_joint1"] = 0.02
            pose["gripper_joint2"] = 0.02
            tr = model.forward_kinematics(pose)
            pairs, depth, ground, _ = collision_state(model, tr, boxes, 2)
            row.append(1 if ("link2", "link5") in pairs else 0)
        print(f"J3={j3:4.0f}: {row}")


if __name__ == "__main__":
    main()
