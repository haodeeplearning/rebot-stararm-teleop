"""Qt3D 三维视图：加载 URDF 网格、按关节角摆姿态、超限变红。"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from PySide6.QtCore import QByteArray, QEvent, QPoint, Qt
from PySide6.QtGui import QColor, QQuaternion, QVector3D
from PySide6.QtWidgets import QVBoxLayout, QWidget
from PySide6.Qt3DCore import Qt3DCore
from PySide6.Qt3DExtras import Qt3DExtras
from PySide6.Qt3DRender import Qt3DRender

from .mesh import stl_to_obj
from .urdf_model import RobotModel

LINK_COLORS = {
    "base_link": (90, 96, 110),
    "link1": (232, 158, 60),
    "link2": (238, 178, 96),
    "link3": (226, 146, 52),
    "link4": (236, 184, 104),
    "link5": (224, 142, 50),
    "link6": (234, 180, 98),
    "link7_left": (120, 128, 140),
    "link7_right": (120, 128, 140),
}
ALARM_COLOR = (232, 64, 64)


def _quaternion_from_matrix(matrix: np.ndarray) -> QQuaternion:
    m = matrix[:3, :3]
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    return QQuaternion(float(w), float(x), float(y), float(z))


def _load_obj(obj_path: Path) -> tuple[np.ndarray, np.ndarray]:
    """返回 (顶点 Nx3, 三角面索引 Mx3)。"""
    verts: list[tuple[float, float, float]] = []
    faces: list[tuple[int, int, int]] = []
    for line in obj_path.read_text(encoding="ascii").splitlines():
        if line.startswith("v "):
            _, x, y, z = line.split()[:4]
            verts.append((float(x), float(y), float(z)))
        elif line.startswith("f "):
            parts = line.split()[1:4]
            faces.append(tuple(int(p.split("/")[0]) - 1 for p in parts))
    return np.asarray(verts, dtype=np.float32), np.asarray(faces, dtype=np.uint32)


def _build_geometry(parent, obj_path: Path):
    """自建 QGeometry（不依赖 ASSIMP 插件）。每个三角面独立顶点 + 面法线。"""
    verts, faces = _load_obj(obj_path)
    tri = verts[faces]  # M x 3 x 3

    normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    lengths[lengths == 0] = 1.0
    normals = normals / lengths

    positions_flat = tri.reshape(-1, 3).astype(np.float32)
    normals_flat = np.repeat(normals, 3, axis=0).astype(np.float32)
    data = np.hstack([positions_flat, normals_flat]).astype(np.float32)
    vertex_count = data.shape[0]

    geometry = Qt3DCore.QGeometry(parent)

    vertex_buffer = Qt3DCore.QBuffer(geometry)
    vertex_buffer.setData(QByteArray(data.tobytes()))
    vertex_buffer.setUsage(Qt3DCore.QBuffer.UsageType.StaticDraw)

    position_attr = Qt3DCore.QAttribute(geometry)
    position_attr.setName(Qt3DCore.QAttribute.defaultPositionAttributeName())
    position_attr.setVertexBaseType(Qt3DCore.QAttribute.VertexBaseType.Float)
    position_attr.setVertexSize(3)
    position_attr.setAttributeType(Qt3DCore.QAttribute.AttributeType.VertexAttribute)
    position_attr.setBuffer(vertex_buffer)
    position_attr.setByteStride(24)
    position_attr.setByteOffset(0)
    position_attr.setCount(vertex_count)

    normal_attr = Qt3DCore.QAttribute(geometry)
    normal_attr.setName(Qt3DCore.QAttribute.defaultNormalAttributeName())
    normal_attr.setVertexBaseType(Qt3DCore.QAttribute.VertexBaseType.Float)
    normal_attr.setVertexSize(3)
    normal_attr.setAttributeType(Qt3DCore.QAttribute.AttributeType.VertexAttribute)
    normal_attr.setBuffer(vertex_buffer)
    normal_attr.setByteStride(24)
    normal_attr.setByteOffset(12)
    normal_attr.setCount(vertex_count)

    geometry.addAttribute(position_attr)
    geometry.addAttribute(normal_attr)
    return geometry


class Arm3DView(QWidget):
    """把 Qt3D 窗口嵌进普通 QWidget。"""

    def __init__(self, model: RobotModel, parent=None) -> None:
        super().__init__(parent)
        self.model = model
        self._transforms: dict[str, Qt3DCore.QTransform] = {}
        self._materials: dict[str, Qt3DExtras.QPhongMaterial] = {}
        self._alarm: set[str] = set()

        self.view = Qt3DExtras.Qt3DWindow()
        self.view.defaultFrameGraph().setClearColor(QColor("#0f172a"))

        self.root = Qt3DCore.QEntity()
        self._build_lights()
        self._build_links()
        self.view.setRootEntity(self.root)

        self.camera = self.view.camera()
        self.camera.lens().setPerspectiveProjection(38.0, 16.0 / 9.0, 0.001, 100.0)
        self.camera.setPosition(QVector3D(0.60, -0.60, 0.40))
        self.camera.setViewCenter(QVector3D(0.0, 0.0, 0.10))
        self.camera.setUpVector(QVector3D(0.0, 0.0, 1.0))

        # 自己的轨道相机：水平 360° 无限绕，俯仰 ±85°
        self._yaw = -45.0
        self._pitch = 22.0
        self._distance = 0.86
        self._center = QVector3D(0.0, 0.0, 0.10)
        self._last_pos: QPoint | None = None

        container = QWidget.createWindowContainer(self.view, self)
        container.setMouseTracking(True)
        container.installEventFilter(self)
        self.view.installEventFilter(self)   # 原生 3D 窗口本身才收得到鼠标事件
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(container)

        self._apply_camera()
        self.update_pose(self.model.forward_kinematics({}))

    # ------------------------------------------------------------------ 相机
    def _apply_camera(self) -> None:
        yaw = math.radians(self._yaw)
        pitch = math.radians(self._pitch)
        horizontal = self._distance * math.cos(pitch)
        self.camera.setPosition(
            self._center
            + QVector3D(
                horizontal * math.sin(yaw),
                -horizontal * math.cos(yaw),
                self._distance * math.sin(pitch),
            )
        )
        self.camera.setViewCenter(self._center)
        self.camera.setUpVector(QVector3D(0.0, 0.0, 1.0))

    def eventFilter(self, obj, event):  # noqa: N802
        etype = event.type()
        if etype == QEvent.Type.MouseButtonPress and event.button() == Qt.MouseButton.LeftButton:
            self._last_pos = event.position().toPoint()
            return True
        if etype == QEvent.Type.MouseMove and self._last_pos is not None:
            pos = event.position().toPoint()
            delta = pos - self._last_pos
            self._last_pos = pos
            self._yaw = (self._yaw - delta.x() * 0.45) % 360.0
            self._pitch = max(-85.0, min(85.0, self._pitch + delta.y() * 0.45))
            self._apply_camera()
            return True
        if etype == QEvent.Type.MouseButtonRelease:
            self._last_pos = None
            return True
        if etype == QEvent.Type.Wheel:
            factor = 0.92 if event.angleDelta().y() > 0 else 1.08
            self._distance = max(0.25, min(2.5, self._distance * factor))
            self._apply_camera()
            return True
        return super().eventFilter(obj, event)

    # ------------------------------------------------------------------ 场景
    def _build_lights(self) -> None:
        key = Qt3DCore.QEntity(self.root)
        key_light = Qt3DRender.QDirectionalLight(key)
        key_light.setWorldDirection(QVector3D(-0.5, 0.6, -1.0))
        key_light.setIntensity(1.15)
        key.addComponent(key_light)

        fill = Qt3DCore.QEntity(self.root)
        fill_light = Qt3DRender.QDirectionalLight(fill)
        fill_light.setWorldDirection(QVector3D(0.8, -0.4, -0.6))
        fill_light.setIntensity(0.45)
        fill.addComponent(fill_light)

    def _build_links(self) -> None:
        for name, link in self.model.links.items():
            if link.mesh is None:
                continue
            obj_path = stl_to_obj(link.mesh)

            entity = Qt3DCore.QEntity(self.root)
            transform = Qt3DCore.QTransform(entity)
            entity.addComponent(transform)
            self._transforms[name] = transform

            renderer = Qt3DRender.QGeometryRenderer(entity)
            renderer.setGeometry(_build_geometry(entity, obj_path))

            r, g, b = LINK_COLORS.get(name, (200, 200, 200))
            material = Qt3DExtras.QPhongMaterial(entity)
            material.setDiffuse(QColor(r, g, b))
            material.setAmbient(QColor(max(20, r // 3), max(20, g // 3), max(20, b // 3)))
            material.setSpecular(QColor(180, 180, 180))
            material.setShininess(40)
            self._materials[name] = material

            mesh_entity = Qt3DCore.QEntity(entity)
            mesh_entity.addComponent(renderer)
            mesh_entity.addComponent(material)

    # ------------------------------------------------------------------ 更新
    def update_pose(self, link_transforms: dict[str, np.ndarray]) -> None:
        for name, transform in self._transforms.items():
            world = link_transforms.get(name)
            if world is None:
                continue
            transform.setTranslation(QVector3D(*map(float, world[:3, 3])))
            transform.setRotation(_quaternion_from_matrix(world))

    def set_alarm(self, names: set[str]) -> None:
        """把超限的连杆染红。"""
        if names == self._alarm:
            return
        self._alarm = set(names)
        for name, material in self._materials.items():
            if name in self._alarm:
                material.setDiffuse(QColor(*ALARM_COLOR))
            else:
                r, g, b = LINK_COLORS.get(name, (200, 200, 200))
                material.setDiffuse(QColor(r, g, b))
