import math
import sys

import numpy as np

sys.path.insert(0, ".")
from app.collision import collision_state, local_boxes, world_boxes
from app.model import Model, load_stl


def world_points(model, transforms, link, want=400):
    pts = []
    for path in model.mesh_files.get(link, []):
        verts, _ = load_stl(path)
        v = verts.reshape(-1, 3).astype(float)
        step = max(1, len(v) // want)
        v = v[::step]
        t = transforms[link]
        pts.append(v @ t[:3, :3].T + t[:3, 3])
    return np.vstack(pts) if pts else np.zeros((0, 3))


def main():
    model = Model.from_urdf("assets/rebot_rs/urdf/ReBot_Arm_RS.urdf")
    boxes = local_boxes(model)
    a_name, b_name = "link2", "link5"
    for ang in (0, -10, -21, -30, -45, -60):
        pose = {f"joint{i}": 0.0 for i in range(1, 7)}
        pose["joint4"] = math.radians(ang)
        pose["gripper_joint1"] = 0.02
        pose["gripper_joint2"] = 0.02
        tr = model.forward_kinematics(pose)
        pairs, depth, ground, _ = collision_state(model, tr, boxes, 2)
        hit = (a_name, b_name) in pairs or (b_name, a_name) in pairs
        pa = world_points(model, tr, a_name)
        pb = world_points(model, tr, b_name)
        d = np.linalg.norm(pa[:, None, :] - pb[None, :, :], axis=2)
        mesh_gap = float(d.min()) * 1000.0
        w = world_boxes(model, tr, boxes)
        print(
            f"J4={ang:6.1f}  盒子判定={'碰' if hit else '不碰'}  "
            f"包围盒穿透={depth * 1000:5.1f}mm  网格实际最近距离={mesh_gap:6.1f}mm  "
            f"pairs={pairs}"
        )


if __name__ == "__main__":
    main()
