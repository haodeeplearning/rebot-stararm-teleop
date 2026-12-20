"""URDF 解析 + 正运动学 + 二进制 STL 读取（不依赖 trimesh/numpy-stl）。"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


def _vec(text: str | None, default=(0.0, 0.0, 0.0)) -> np.ndarray:
    if not text:
        return np.array(default, dtype=float)
    parts = [float(v) for v in text.replace(",", " ").split()]
    return np.array(parts[:3], dtype=float)


def _rpy(rpy: np.ndarray) -> np.ndarray:
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def _axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    norm = np.linalg.norm(axis)
    if norm < 1e-9:
        return np.eye(4)
    x, y, z = axis / norm
    c, s = math.cos(angle), math.sin(angle)
    C = 1 - c
    rot = np.array(
        [
            [x * x * C + c, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, y * y * C + c, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, z * z * C + c],
        ]
    )
    out = np.eye(4)
    out[:3, :3] = rot
    return out


@dataclass
class Joint:
    name: str
    parent: str
    child: str
    kind: str                      # revolute / prismatic / fixed
    origin: np.ndarray             # 4x4
    axis: np.ndarray
    lower: float
    upper: float
    mimic: str | None = None
    mimic_multiplier: float = 1.0


@dataclass
class Model:
    joints: dict[str, Joint] = field(default_factory=dict)
    links: list[str] = field(default_factory=list)
    mesh_files: dict[str, list[Path]] = field(default_factory=dict)

    @classmethod
    def from_urdf(cls, path: str | Path) -> "Model":
        import xml.etree.ElementTree as ET

        path = Path(path)
        root = ET.parse(path).getroot()
        mesh_root = path.parent.parent  # .../assets/rebot_rs
        model = cls()
        for link in root.findall("link"):
            name = link.get("name")
            model.links.append(name)
            meshes: list[Path] = []
            for mesh in link.findall("visual/geometry/mesh"):
                rel = mesh.get("filename", "").replace("package://", "")
                # 兼容 package://pkg/meshes/x.STL 这种写法：依次尝试 原路径 / 去包名 / 只留文件名
                candidates = [
                    (path.parent / rel).resolve(),
                    mesh_root / rel,
                ]
                if "/" in rel:
                    candidates.append(mesh_root / rel.split("/", 1)[1])
                candidates.append(mesh_root / "meshes" / Path(rel).name)
                for candidate in candidates:
                    if candidate.exists():
                        meshes.append(candidate)
                        break
            if meshes:
                model.mesh_files[name] = meshes
        for el in root.findall("joint"):
            kind = el.get("type")
            if kind not in ("revolute", "continuous", "prismatic", "fixed"):
                continue
            o = el.find("origin")
            xyz = _vec(o.get("xyz") if o is not None else None)
            rpy = _rpy(_vec(o.get("rpy") if o is not None else None))
            origin = np.eye(4)
            origin[:3, :3] = rpy
            origin[:3, 3] = xyz
            a = el.find("axis")
            axis = _vec(a.get("xyz") if a is not None else None, (0.0, 0.0, 1.0))
            lim = el.find("limit")
            if kind == "fixed":
                lo = hi = 0.0
            else:
                lo = float(lim.get("lower", 0.0)) if lim is not None else 0.0
                hi = float(lim.get("upper", 0.0)) if lim is not None else 0.0
            mimic = el.find("mimic")
            model.joints[el.get("name")] = Joint(
                name=el.get("name"),
                parent=el.find("parent").get("link"),
                child=el.find("child").get("link"),
                kind=kind,
                origin=origin,
                axis=axis,
                lower=lo,
                upper=hi,
                mimic=mimic.get("joint") if mimic is not None else None,
                mimic_multiplier=float(mimic.get("multiplier", 1.0)) if mimic is not None else 1.0,
            )
        return model

    def ordered_joints(self) -> list[Joint]:
        children = {j.child for j in self.joints.values()}
        roots = [name for name in self.links if name not in children]
        chain: list[Joint] = []

        def walk(link: str) -> None:
            for joint in self.joints.values():
                if joint.parent == link:
                    chain.append(joint)
                    walk(joint.child)

        for root in roots:
            walk(root)
        return chain

    def movable_joints(self) -> list[Joint]:
        return [j for j in self.ordered_joints() if j.kind != "fixed" and j.mimic is None]

    def forward_kinematics(self, angles: dict[str, float]) -> dict[str, np.ndarray]:
        transforms: dict[str, np.ndarray] = {}
        for joint in self.ordered_joints():
            if joint.mimic:
                base = angles.get(joint.mimic, 0.0) * joint.mimic_multiplier
                value = base
            else:
                value = angles.get(joint.name, 0.0)
            local = joint.origin.copy()
            if joint.kind == "revolute":
                local = local @ _axis_angle(joint.axis, value)
            elif joint.kind == "prismatic":
                move = np.eye(4)
                move[:3, 3] = joint.axis / (np.linalg.norm(joint.axis) or 1.0) * value
                local = local @ move
            parent = transforms.get(joint.parent, np.eye(4))
            transforms[joint.child] = parent @ local
        return transforms


_STL_CACHE: dict[Path, tuple[np.ndarray, np.ndarray]] = {}


def load_stl(path: str | Path) -> tuple[np.ndarray, np.ndarray]:
    """返回 (三角形顶点 [N,3,3], 面法线 [N,3])，float32。"""
    path = Path(path)
    cached = _STL_CACHE.get(path)
    if cached is not None:
        return cached

    data = path.read_bytes()
    if len(data) >= 84 and struct.unpack("<I", data[80:84])[0] == (len(data) - 84) // 50:
        count = struct.unpack("<I", data[80:84])[0]
        raw = np.frombuffer(data[84:], dtype=np.uint8).reshape(count, 50)
        normals = np.ascontiguousarray(raw[:, :12]).view("<f4").reshape(count, 3)
        verts = np.ascontiguousarray(raw[:, 12:48]).view("<f4").reshape(count, 3, 3)
        verts = verts.astype(np.float32)
        normals = normals.astype(np.float32)
    else:
        # ASCII STL 兜底
        verts_list = []
        for line in data.decode("ascii", "ignore").splitlines():
            line = line.strip()
            if line.startswith("vertex"):
                _, x, y, z = line.split()[:4]
                verts_list.append((float(x), float(y), float(z)))
        arr = np.array(verts_list, dtype=np.float32).reshape(-1, 3, 3)
        verts = arr
        n = np.cross(arr[:, 1] - arr[:, 0], arr[:, 2] - arr[:, 0])
        normals = (n / (np.linalg.norm(n, axis=1, keepdims=True) + 1e-9)).astype(np.float32)

    _STL_CACHE[path] = (verts, normals)
    return verts, normals
