"""reBot 的连杆包围盒（OBB）碰撞 + 触地检测。"""

from __future__ import annotations

from itertools import combinations

import numpy as np

from .model import Model, load_stl

MIN_DEPTH = 0.02      # 穿透深度超过 20mm 才算碰撞（大臂尺寸大）
SHRINK = 0.85         # 包围盒整体再缩小 5%（90% → 85%），进一步压掉虚拟盒虚胖的误报
MARGIN = 0.0
GROUND_Z = -0.02   # 允许 2cm 的下探，避免仿真里轻微擦地就报警


def _pca_box(points: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """对点云做 PCA，得到贴合更紧的有向包围盒 (center, axes, half)。"""
    center = points.mean(axis=0)
    centered = points - center
    cov = np.cov(centered.T)
    values, vectors = np.linalg.eigh(cov)
    order = np.argsort(values)[::-1]
    axes = vectors[:, order]
    # 保证右手系
    if np.linalg.det(axes) < 0:
        axes[:, 2] *= -1.0
    local = centered @ axes
    low = local.min(axis=0) - MARGIN
    high = local.max(axis=0) + MARGIN
    box_center = center + axes @ ((low + high) / 2.0)
    return box_center, axes, (high - low) / 2.0 * SHRINK


def local_boxes(model: Model) -> dict[str, tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """link -> (center, axes, half_extent)，link 坐标系下的有向包围盒。"""
    boxes: dict[str, tuple[np.ndarray, np.ndarray, np.ndarray]] = {}
    for link, paths in model.mesh_files.items():
        chunks = []
        for path in paths:
            try:
                verts, _ = load_stl(path)
            except Exception:
                continue
            if len(verts) == 0:
                continue
            chunks.append(verts.reshape(-1, 3))
        if not chunks:
            continue
        points = np.vstack(chunks)
        # 点太多时抽样，PCA 足够准
        if len(points) > 20000:
            step = max(1, len(points) // 20000)
            points = points[::step]
        boxes[link] = _pca_box(points)
    return boxes


def _dot(u, v) -> float:
    return u[0] * v[0] + u[1] * v[1] + u[2] * v[2]


class OBB:
    """有向包围盒：内部用纯 Python 标量，避免 numpy 小数组开销。"""

    __slots__ = ("center", "axes", "half", "radius", "min_z", "_c", "_ax", "_h")

    def __init__(self, center: np.ndarray, axes: np.ndarray, half: np.ndarray) -> None:
        self.center = center
        self.axes = axes
        self.half = half
        self.radius = float(np.linalg.norm(half))
        self.min_z = float(center[2]) - float(np.sum(np.abs(axes[2, :]) * half))
        self._c = (float(center[0]), float(center[1]), float(center[2]))
        self._ax = [tuple(float(v) for v in axes[:, i]) for i in range(3)]
        self._h = tuple(float(v) for v in half)

    def corners(self) -> np.ndarray:
        signs = np.array(
            [[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], dtype=float
        )
        return self.center + (signs * self.half) @ self.axes.T


def overlap_depth(a: OBB, b: OBB) -> float:
    t = (b._c[0] - a._c[0], b._c[1] - a._c[1], b._c[2] - a._c[2])
    ah, bh = a._h, b._h
    aax, bax = a._ax, b._ax

    def project(axis) -> float:
        ra = 0.0
        rb = 0.0
        for k in range(3):
            ra += abs(_dot(aax[k], axis)) * ah[k]
            rb += abs(_dot(bax[k], axis)) * bh[k]
        return ra + rb - abs(_dot(t, axis))

    depth = 1e9
    for i in range(3):
        gap = project(aax[i])
        if gap <= 0:
            return 0.0
        depth = min(depth, gap)
    for j in range(3):
        gap = project(bax[j])
        if gap <= 0:
            return 0.0
        depth = min(depth, gap)
    for i in range(3):
        u = aax[i]
        for j in range(3):
            v = bax[j]
            axis = (
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            )
            norm = (axis[0] ** 2 + axis[1] ** 2 + axis[2] ** 2) ** 0.5
            if norm < 1e-9:
                continue
            axis = (axis[0] / norm, axis[1] / norm, axis[2] / norm)
            gap = project(axis)
            if gap <= 0:
                return 0.0
            depth = min(depth, gap)
    return depth

_DIST_CACHE: dict[int, dict[frozenset, int]] = {}
_PAIR_CACHE: dict[tuple, list[tuple[str, str]]] = {}


def world_boxes(
    model: Model,
    transforms: dict[str, np.ndarray],
    boxes: dict[str, tuple[np.ndarray, np.ndarray, np.ndarray]],
) -> dict[str, OBB]:
    result: dict[str, OBB] = {}
    for name, (center, axes, half) in boxes.items():
        world = transforms.get(name)
        if world is None:
            continue
        rotation = world[:3, :3]
        result[name] = OBB(rotation @ center + world[:3, 3], rotation @ axes, half)
    return result

def chain_distances(model: Model) -> dict[frozenset, int]:
    cached = _DIST_CACHE.get(id(model))
    if cached is not None:
        return cached
    neighbors: dict[str, set[str]] = {}
    for joint in model.joints.values():
        if joint.kind == "fixed":
            continue
        neighbors.setdefault(joint.child, set()).add(joint.parent)
        neighbors.setdefault(joint.parent, set()).add(joint.child)
    distances: dict[frozenset, int] = {}
    for start in model.links:
        seen = {start: 0}
        queue = [start]
        while queue:
            node = queue.pop(0)
            depth = seen[node]
            for nb in neighbors.get(node, ()):
                if nb not in seen:
                    seen[nb] = depth + 1
                    queue.append(nb)
        for target, dist in seen.items():
            if target != start:
                distances[frozenset((start, target))] = dist
    _DIST_CACHE[id(model)] = distances
    return distances


def check_collisions(
    model: Model,
    transforms: dict[str, np.ndarray],
    boxes: dict[str, tuple[np.ndarray, np.ndarray, np.ndarray]],
    skip_distance: int = 1,
) -> list[tuple[str, str]]:
    world = world_boxes(model, transforms, boxes)
    distances = chain_distances(model)
    pairs: list[tuple[str, str]] = []
    # 夹爪装配件与 link4 的包围盒在腕部弯折时会误重叠，忽略
    skip = {
        frozenset(("gripper_left", "gripper_right")),
        frozenset(("link4", "gripper_end")),
    }
    names = sorted(world)
    for a, b in combinations(names, 2):
        key = frozenset((a, b))
        if key in skip:
            continue
        if distances.get(key, 99) <= skip_distance:
            continue
        if overlap_depth(world[a], world[b]) >= MIN_DEPTH:
            pairs.append((a, b))
    return pairs


def collision_state(
    model: Model,
    transforms: dict[str, np.ndarray],
    boxes: dict[str, tuple[np.ndarray, np.ndarray, np.ndarray]],
    skip_distance: int = 2,
    ground_z: float = GROUND_Z,
) -> tuple[list[tuple[str, str]], float, list[str], float]:
    """返回 (碰撞对, 最大穿透深度, 触地连杆, 最大触地深度)。"""
    world = world_boxes(model, transforms, boxes)
    names = tuple(sorted(world))
    cache_key = (names, skip_distance)
    candidate_pairs = _PAIR_CACHE.get(cache_key)
    if candidate_pairs is None:
        distances = chain_distances(model)
        # 夹爪装配件与 link4 的包围盒在腕部弯折时会误重叠，忽略
        skip = {
            frozenset(("gripper_left", "gripper_right")),
            frozenset(("link4", "gripper_end")),
        }
        candidate_pairs = [
            (a, b)
            for a, b in combinations(names, 2)
            if frozenset((a, b)) not in skip
            and distances.get(frozenset((a, b)), 99) > skip_distance
        ]
        _PAIR_CACHE[cache_key] = candidate_pairs
    pairs: list[tuple[str, str]] = []
    max_depth = 0.0
    for a, b in candidate_pairs:
        box_a, box_b = world[a], world[b]
        # 外接球剪枝：明显分开的直接跳过，省掉 15 轴 SAT
        if np.linalg.norm(box_a.center - box_b.center) > (box_a.radius + box_b.radius) * 1.05:
            continue
        depth = overlap_depth(box_a, box_b)
        if depth >= MIN_DEPTH:
            pairs.append((a, b))
            max_depth = max(max_depth, depth)
    ground: list[str] = []
    max_ground = 0.0
    for name, box in world.items():
        low = box.min_z
        if low < ground_z:
            ground.append(name)
            max_ground = max(max_ground, ground_z - low)
    return pairs, max_depth, ground, max_ground


def ground_hits(world: dict[str, OBB], ground_z: float = GROUND_Z) -> list[str]:
    return [name for name, box in world.items() if box.corners()[:, 2].min() < ground_z]
