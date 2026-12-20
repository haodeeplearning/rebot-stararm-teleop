"""连杆包围盒（OBB）碰撞检测。

每个 link 用网格在自身坐标系下的 AABB 得到一个 OBB，随正解变换到世界系，
再用 SAT（15 根轴）判断两两是否相交。
"""

from __future__ import annotations

from itertools import combinations
from pathlib import Path

import numpy as np

from .mesh import stl_to_obj
from .urdf_model import RobotModel

MARGIN = -0.003      # 包围盒每边收缩 5mm，削掉盒子“虚胖”的部分，减少折叠姿态的误报
MIN_DEPTH = 0.008     # 穿透深度超过 8mm 才算碰撞，过滤贴边误报
GROUND_Z = 0.0        # 地面高度


def _load_vertices(obj_path: Path) -> np.ndarray:
    verts = []
    for line in obj_path.read_text(encoding="ascii").splitlines():
        if line.startswith("v "):
            _, x, y, z = line.split()[:4]
            verts.append((float(x), float(y), float(z)))
    return np.asarray(verts, dtype=np.float64)


def local_boxes(model: RobotModel) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """link -> (center, half_extent)，都是 link 坐标系下的值。"""
    boxes: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for name, link in model.links.items():
        if link.mesh is None:
            continue
        verts = _load_vertices(stl_to_obj(link.mesh))
        if len(verts) == 0:
            continue
        low = verts.min(axis=0) - MARGIN
        high = verts.max(axis=0) + MARGIN
        center = (low + high) / 2.0
        half = (high - low) / 2.0
        boxes[name] = (center, half)
    return boxes


class OBB:
    __slots__ = ("center", "axes", "half", "name")

    def __init__(self, name: str, center: np.ndarray, axes: np.ndarray, half: np.ndarray) -> None:
        self.name = name
        self.center = center      # 世界坐标
        self.axes = axes          # 3x3，列是三个单位轴
        self.half = half          # 三轴半长

    def corners(self) -> np.ndarray:
        signs = np.array(
            [[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)],
            dtype=float,
        )
        return self.center + (signs * self.half) @ self.axes.T


def world_boxes(
    model: RobotModel,
    transforms: dict[str, np.ndarray],
    boxes: dict[str, tuple[np.ndarray, np.ndarray]],
) -> dict[str, OBB]:
    result: dict[str, OBB] = {}
    for name, (center, half) in boxes.items():
        world = transforms.get(name)
        if world is None:
            continue
        rotation = world[:3, :3]
        world_center = rotation @ center + world[:3, 3]
        result[name] = OBB(name, world_center, rotation, half)
    return result


def _obb_overlap_depth(a: OBB, b: OBB) -> float:
    """SAT：返回穿透深度（米），不相交返回 0。"""
    t = b.center - a.center
    axes_a = a.axes
    axes_b = b.axes
    depth = 1e9

    def project(axis: np.ndarray) -> float:
        ra = float(np.sum(a.half * np.abs(axes_a.T @ axis)))
        rb = float(np.sum(b.half * np.abs(axes_b.T @ axis)))
        return ra + rb - abs(float(np.dot(t, axis)))

    for i in range(3):
        gap = project(axes_a[:, i])
        if gap <= 0:
            return 0.0
        depth = min(depth, gap)
    for j in range(3):
        gap = project(axes_b[:, j])
        if gap <= 0:
            return 0.0
        depth = min(depth, gap)
    for i in range(3):
        for j in range(3):
            axis = np.cross(axes_a[:, i], axes_b[:, j])
            norm = np.linalg.norm(axis)
            if norm < 1e-9:
                continue
            gap = project(axis / norm)
            if gap <= 0:
                return 0.0
            depth = min(depth, gap)
    return depth


def _link_distances(model: RobotModel) -> dict[frozenset[str], int]:
    """两两 link 在运动链上的跳数（相邻=1）。"""
    neighbors: dict[str, set[str]] = {}
    for joint in model.joints.values():
        neighbors.setdefault(joint.child, set()).add(joint.parent)
        neighbors.setdefault(joint.parent, set()).add(joint.child)

    distances: dict[frozenset[str], int] = {}
    for start in model.links:
        seen = {start: 0}
        queue = [start]
        while queue:
            node = queue.pop(0)
            depth = seen[node]
            for nb in neighbors.get(node, ()):  # type: ignore[arg-type]
                if nb not in seen:
                    seen[nb] = depth + 1
                    queue.append(nb)
        for target, dist in seen.items():
            if target != start:
                distances[frozenset((start, target))] = dist
    return distances


def check_collisions(
    model: RobotModel,
    transforms: dict[str, np.ndarray],
    boxes: dict[str, tuple[np.ndarray, np.ndarray]],
    skip_distance: int = 2,
) -> list[tuple[str, str]]:
    """返回互相穿模的 link 对。

    运动链上相距 <= skip_distance 的连杆（父子、隔一个关节）互相重叠属于正常装配，
    直接跳过，避免误报。
    """
    world = world_boxes(model, transforms, boxes)
    pairs: list[tuple[str, str]] = []
    distances = _link_distances(model)

    skip: set[frozenset[str]] = {frozenset(("link7_left", "link7_right"))}

    names = sorted(world)
    for a, b in combinations(names, 2):
        key = frozenset((a, b))
        if key in skip:
            continue
        if distances.get(key, 99) <= skip_distance:
            continue
        depth = _obb_overlap_depth(world[a], world[b])
        if depth >= MIN_DEPTH:
            pairs.append((a, b))
    return pairs


def ground_hits(world: dict[str, OBB], ground_z: float = GROUND_Z) -> list[str]:
    hits = []
    for name, box in world.items():
        if box.corners()[:, 2].min() < ground_z:
            hits.append(name)
    return hits
