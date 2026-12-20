import math
import sys

import numpy as np

sys.path.insert(0, ".")
from app.model import Model, load_stl

N = 2500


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
    for ang in (-20, -30, -45, -60, -75, -89):
        pose = {f"joint{i}": 0.0 for i in range(1, 7)}
        pose["joint4"] = math.radians(ang)
        pose["gripper_joint1"] = 0.02
        pose["gripper_joint2"] = 0.02
        tr = model.forward_kinematics(pose)
        a = cloud(model, tr, "link2")
        b = cloud(model, tr, "link5")
        print(f"J4={ang:5.1f}  link2/link5 网格最近 {min_gap(a, b) * 1000:6.2f} mm")


if __name__ == "__main__":
    main()
