"""URDF 解析 + 正运动学（只依赖标准库和 numpy）。"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


def _vec(text: str | None, default=(0.0, 0.0, 0.0)) -> np.ndarray:
    if not text:
        return np.array(default, dtype=float)
    return np.array([float(x) for x in text.split()], dtype=float)


def _rpy_matrix(rpy: np.ndarray) -> np.ndarray:
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def _axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    norm = np.linalg.norm(axis)
    if norm < 1e-9:
        return np.eye(4)
    x, y, z = axis / norm
    c, s = math.cos(angle), math.sin(angle)
    c1 = 1 - c
    r = np.array(
        [
            [c + x * x * c1, x * y * c1 - z * s, x * z * c1 + y * s],
            [y * x * c1 + z * s, c + y * y * c1, y * z * c1 - x * s],
            [z * x * c1 - y * s, z * y * c1 + x * s, c + z * z * c1],
        ],
        dtype=float,
    )
    m = np.eye(4)
    m[:3, :3] = r
    return m


def _translation(xyz: np.ndarray) -> np.ndarray:
    m = np.eye(4)
    m[:3, 3] = xyz
    return m


@dataclass
class Joint:
    name: str
    parent: str
    child: str
    origin: np.ndarray  # 4x4
    axis: np.ndarray
    lower: float
    upper: float
    kind: str = "revolute"
    mimic: str | None = None
    mimic_multiplier: float = 1.0

    @property
    def lower_deg(self) -> float:
        return math.degrees(self.lower)

    @property
    def upper_deg(self) -> float:
        return math.degrees(self.upper)


@dataclass
class Link:
    name: str
    mesh: Path | None = None
    color: tuple[int, int, int] = (200, 200, 200)


@dataclass
class RobotModel:
    name: str
    links: dict[str, Link] = field(default_factory=dict)
    joints: dict[str, Joint] = field(default_factory=dict)
    root: str = ""
    chain: list[str] = field(default_factory=list)  # 从 root 往下的关节顺序

    # ------------------------------------------------------------------ 解析
    @classmethod
    def from_urdf(cls, urdf_path: str | Path) -> "RobotModel":
        urdf_path = Path(urdf_path)
        tree = ET.parse(urdf_path)
        root = tree.getroot()
        mesh_dir = urdf_path.parent.parent / "meshes"  # assets/urdf/x.urdf -> assets/meshes

        model = cls(name=root.get("name", "robot"))

        for link_el in root.findall("link"):
            name = link_el.get("name", "")
            mesh = None
            visual = link_el.find("visual")
            if visual is not None:
                geo = visual.find("geometry")
                if geo is not None and geo.find("mesh") is not None:
                    filename = geo.find("mesh").get("filename", "")
                    base = filename.rsplit("/", 1)[-1]
                    candidate = mesh_dir / base
                    if candidate.exists():
                        mesh = candidate
            model.links[name] = Link(name=name, mesh=mesh)

        for joint_el in root.findall("joint"):
            joint_type = joint_el.get("type", "revolute")
            if joint_type not in ("revolute", "continuous", "fixed"):
                continue
            origin_el = joint_el.find("origin")
            axis_el = joint_el.find("axis")
            limit_el = joint_el.find("limit")
            mimic_el = joint_el.find("mimic")

            xyz = _vec(origin_el.get("xyz") if origin_el is not None else None)
            rpy = _vec(origin_el.get("rpy") if origin_el is not None else None)
            origin = _translation(xyz) @ np.block(
                [[_rpy_matrix(rpy), np.zeros((3, 1))], [np.zeros((1, 3)), np.ones((1, 1))]]
            )
            axis = _vec(axis_el.get("xyz") if axis_el is not None else None, (0.0, 0.0, 1.0))
            if joint_type == "fixed":
                lower = upper = 0.0
            else:
                lower = float(limit_el.get("lower", "0")) if limit_el is not None else -math.pi
                upper = float(limit_el.get("upper", "0")) if limit_el is not None else math.pi

            joint = Joint(
                name=joint_el.get("name", ""),
                parent=joint_el.find("parent").get("link"),
                child=joint_el.find("child").get("link"),
                origin=origin,
                axis=axis,
                lower=lower,
                upper=upper,
                kind="fixed" if joint_type == "fixed" else "revolute",
            )
            if mimic_el is not None:
                joint.mimic = mimic_el.get("joint")
                joint.mimic_multiplier = float(mimic_el.get("multiplier", "1"))
            model.joints[joint.name] = joint

        children = {j.child for j in model.joints.values()}
        roots = [name for name in model.links if name not in children]
        model.root = roots[0] if roots else next(iter(model.links))

        # 按父子关系排出关节链
        by_parent: dict[str, list[Joint]] = {}
        for joint in model.joints.values():
            by_parent.setdefault(joint.parent, []).append(joint)

        def walk(link_name: str) -> None:
            for joint in by_parent.get(link_name, []):
                model.chain.append(joint.name)
                walk(joint.child)

        walk(model.root)
        return model

    # ------------------------------------------------------------------ 查询
    def joints_in_order(self) -> list[Joint]:
        return [self.joints[name] for name in self.chain]

    def movable_joints(self) -> list[Joint]:
        """不含 mimic、不含 fixed 的主动关节（J1..J6 + 夹爪）。"""
        return [j for j in self.joints_in_order() if j.mimic is None and j.kind != "fixed"]

    # ------------------------------------------------------------------ 正解
    def forward_kinematics(self, angles: dict[str, float]) -> dict[str, np.ndarray]:
        """angles: 关节名 -> 弧度。返回每个 link 的世界变换 4x4。"""
        transforms: dict[str, np.ndarray] = {self.root: np.eye(4)}

        def apply(joint: Joint, base: np.ndarray) -> None:
            angle = angles.get(joint.name, 0.0)
            if joint.mimic is not None:
                angle = angles.get(joint.mimic, 0.0) * joint.mimic_multiplier
            world = base @ joint.origin @ _axis_angle_matrix(joint.axis, angle)
            transforms[joint.child] = world

        def walk(link_name: str) -> None:
            for joint in self.joints.values():
                if joint.parent != link_name:
                    continue
                if joint.child in transforms:
                    continue
                apply(joint, transforms[link_name])
                walk(joint.child)

        walk(self.root)
        return transforms
