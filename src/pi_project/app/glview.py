"""reBot 的 3D 显示：QOpenGLWidget + 每根连杆合并成一个 VBO。"""

from __future__ import annotations

import math
import os
import time

import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtGui import QMatrix4x4, QVector3D
from PySide6.QtOpenGL import QOpenGLBuffer, QOpenGLShader, QOpenGLShaderProgram
from PySide6.QtOpenGLWidgets import QOpenGLWidget
from PySide6.QtWidgets import QWidget

from .model import Model, load_stl

GL_TRIANGLES = 0x0004
GL_LINES = 0x0001
GL_DYNAMIC_DRAW = 0x88E8
GL_FLOAT = 0x1406
GL_COLOR_BUFFER_BIT = 0x4000
GL_DEPTH_BUFFER_BIT = 0x0100
GL_DEPTH_TEST = 0x0B71

VERT = """
#version 130
in vec3 aPos;
in vec3 aNormal;
uniform mat4 uMVP;
uniform mat4 uNormalMat;
out vec3 vNormal;
void main() {
    vNormal = (uNormalMat * vec4(aNormal, 0.0)).xyz;
    gl_Position = uMVP * vec4(aPos, 1.0);
}
"""

FRAG = """
#version 130
in vec3 vNormal;
uniform vec3 uColor;
out vec4 fragColor;
void main() {
    vec3 n = normalize(vNormal);
    if (length(n) < 0.01) { fragColor = vec4(uColor, 1.0); return; }
    vec3 lightDir = normalize(vec3(0.35, -0.55, 0.75));
    float diff = max(dot(n, lightDir), 0.0);
    fragColor = vec4(uColor * (0.42 + 0.58 * diff), 1.0);
}
"""

LINK_COLORS = {
    "base_link": (0.55, 0.58, 0.62),
    "link1": (0.85, 0.55, 0.15),
    "link2": (0.93, 0.63, 0.19),
    "link3": (0.96, 0.72, 0.28),
    "link4": (0.88, 0.58, 0.18),
    "link5": (0.98, 0.78, 0.35),
    "link6": (0.90, 0.62, 0.22),
    "gripper_end": (0.70, 0.72, 0.75),
    "gripper_left": (0.62, 0.65, 0.70),
    "gripper_right": (0.62, 0.65, 0.70),
}


class ArmGLView(QOpenGLWidget):
    def __init__(self, model: Model, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.model = model
        self._vertices: dict[str, np.ndarray] = {}
        self._buffers: dict[str, tuple[QOpenGLBuffer, int]] = {}
        self._transforms: dict[str, np.ndarray] = {}
        self._alarm: set[str] = set()
        self._show_boxes = False
        self._box_buf = None
        self._box_count = 0
        self._program: QOpenGLShaderProgram | None = None
        self._yaw = -45.0
        self._pitch = 22.0
        self._distance = 0.95
        self._center = QVector3D(0.0, 0.0, 0.25)
        self._last_pos = None
        self._panning = False
        self._last_request = 0.0
        self._prev_pose: dict[str, np.ndarray] | None = None
        self._dbg_n = 0
        self._dbg_t = 0.0
        self.setMinimumSize(360, 320)
        self._load_meshes()

    # ------------------------------------------------------------ 资源
    def _load_meshes(self) -> None:
        for link, paths in self.model.mesh_files.items():
            chunks = []
            for path in paths:
                name = path.name.lower()
                # 跳过纯装饰件（pla 打印件），保证每根连杆至少留一个网格
                if name.startswith("pla") and len(paths) > 1:
                    continue
                try:
                    verts, normals = load_stl(path)
                except Exception:
                    continue
                chunks.append(
                    np.concatenate(
                        [verts.reshape(-1, 3), normals.repeat(3, axis=0)], axis=1
                    )
                )
            if not chunks:
                continue
            data = np.concatenate(chunks, axis=0).reshape(-1, 6).astype(np.float32)
            self._vertices[link] = data

    def _camera(self) -> tuple[np.ndarray, np.ndarray]:
        yaw = math.radians(self._yaw)
        pitch = math.radians(self._pitch)
        horiz = self._distance * math.cos(pitch)
        eye = np.array(
            [
                self._center.x() + horiz * math.sin(yaw),
                self._center.y() - horiz * math.cos(yaw),
                self._center.z() + self._distance * math.sin(pitch),
            ],
            dtype=float,
        )
        target = np.array([self._center.x(), self._center.y(), self._center.z()], dtype=float)

        forward = target - eye
        forward /= np.linalg.norm(forward) + 1e-9
        up = np.array([0.0, 0.0, 1.0])
        right = np.cross(forward, up)
        right /= np.linalg.norm(right) + 1e-9
        up2 = np.cross(right, forward)

        view = np.eye(4)
        view[0, :3] = right
        view[1, :3] = up2
        view[2, :3] = -forward
        view[0, 3] = -right @ eye
        view[1, 3] = -up2 @ eye
        view[2, 3] = forward @ eye

        fov = math.radians(45.0)
        aspect = self.width() / max(1, self.height())
        near, far = 0.05, 20.0
        f = 1.0 / math.tan(fov / 2.0)
        proj = np.zeros((4, 4))
        proj[0, 0] = f / aspect
        proj[1, 1] = f
        proj[2, 2] = (far + near) / (near - far)
        proj[2, 3] = 2 * far * near / (near - far)
        proj[3, 2] = -1.0
        return proj, view

    def initializeGL(self) -> None:
        self.gl = self.context().functions()
        program = QOpenGLShaderProgram(self)
        program.addShaderFromSourceCode(QOpenGLShader.Vertex, VERT)
        program.addShaderFromSourceCode(QOpenGLShader.Fragment, FRAG)
        program.bindAttributeLocation("aPos", 0)
        program.bindAttributeLocation("aNormal", 1)
        program.link()
        self._program = program

        for link, data in self._vertices.items():
            buffer = QOpenGLBuffer(QOpenGLBuffer.Type.VertexBuffer)
            buffer.create()
            buffer.bind()
            buffer.allocate(data.tobytes(), data.nbytes)
            buffer.release()
            self._buffers[link] = (buffer, len(data))

        self._box_buf = QOpenGLBuffer(QOpenGLBuffer.Type.VertexBuffer)
        self._box_buf.create()

        self.gl.glEnable(GL_DEPTH_TEST)
        self.gl.glClearColor(0.055, 0.09, 0.16, 1.0)
        self._dbg_t = 0.0
        self._dbg_n = 0
        self._paint_count = 0

    def paintGL(self) -> None:
        gl = self.gl
        gl.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        if self._program is None:
            return
        proj, view = self._camera()
        program = self._program
        program.bind()

        for link, (buffer, count) in self._buffers.items():
            world = self._transforms.get(link)
            if world is None:
                continue
            mvp = proj @ view @ world
            normal4 = np.eye(4)
            normal4[:3, :3] = world[:3, :3]
            program.setUniformValue("uMVP", QMatrix4x4(*[float(v) for v in mvp.reshape(-1)]))
            program.setUniformValue(
                "uNormalMat", QMatrix4x4(*[float(v) for v in normal4.reshape(-1)])
            )
            if link in self._alarm:
                color = (0.92, 0.18, 0.18)
            else:
                color = LINK_COLORS.get(link, (0.8, 0.65, 0.3))
            program.setUniformValue("uColor", QVector3D(*color))
            buffer.bind()
            stride = 6 * 4
            program.enableAttributeArray(0)
            program.setAttributeBuffer(0, GL_FLOAT, 0, 3, stride)
            program.enableAttributeArray(1)
            program.setAttributeBuffer(1, GL_FLOAT, 3 * 4, 3, stride)
            gl.glDrawArrays(GL_TRIANGLES, 0, count)
            buffer.release()
        if self._show_boxes:
            self._draw_boxes(proj, view, program)
        program.release()

        if os.environ.get("REBOT_GL_DEBUG"):
            now = time.perf_counter()
            self._dbg_n += 1
            if self._dbg_t == 0.0:
                self._dbg_t = now
            if self._dbg_n % 30 == 0:
                fps = 30.0 / max(now - self._dbg_t, 1e-6)
                self._dbg_t = now
                print(f"[GL] paint fps={fps:.1f}", flush=True)

    # ------------------------------------------------------------ 交互
    def set_boxes(self, boxes: dict) -> None:
        self._local_boxes = dict(boxes)

    def set_show_boxes(self, on: bool) -> None:
        self._show_boxes = bool(on)
        self.update()

    def _draw_boxes(self, proj, view, program) -> None:
        """把每个连杆的 OBB（有向包围盒）画成线框。"""
        if not self._local_boxes:
            return
        signs = np.array(
            [[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], dtype=float
        )
        edges = [
            (0, 1), (0, 2), (0, 4), (1, 3), (1, 5), (2, 3),
            (2, 6), (3, 7), (4, 5), (4, 6), (5, 7), (6, 7),
        ]
        normal, alarm = [], []
        for link, (center, axes, half) in self._local_boxes.items():
            world = self._transforms.get(link)
            if world is None:
                continue
            rotation = world[:3, :3]
            world_axes = rotation @ axes
            corners = rotation @ center + world[:3, 3] + (signs * half) @ world_axes.T
            bucket = alarm if link in self._alarm else normal
            for a, b in edges:
                for index in (a, b):
                    bucket.append([*corners[index], 0.0, 0.0, 0.0])

        mvp = proj @ view
        program.setUniformValue("uMVP", QMatrix4x4(*[float(v) for v in mvp.reshape(-1)]))
        program.setUniformValue("uNormalMat", QMatrix4x4())
        stride = 6 * 4
        for rows, color in ((normal, (0.20, 0.85, 1.0)), (alarm, (1.0, 0.25, 0.25))):
            if not rows:
                continue
            data = np.array(rows, dtype=np.float32)
            program.setUniformValue("uColor", QVector3D(*color))
            self._box_buf.bind()
            self._box_buf.allocate(data.tobytes(), data.nbytes)
            program.enableAttributeArray(0)
            program.setAttributeBuffer(0, GL_FLOAT, 0, 3, stride)
            program.enableAttributeArray(1)
            program.setAttributeBuffer(1, GL_FLOAT, 3 * 4, 3, stride)
            self.gl.glDrawArrays(GL_LINES, 0, len(data))
            self._box_buf.release()
    def set_alarm(self, links: set[str]) -> None:
        if links != self._alarm:
            self._alarm = set(links)
            self.update()

    def update_pose(self, transforms: dict[str, np.ndarray]) -> None:
        self._transforms = transforms
        now = time.perf_counter()
        if now - self._last_request < 0.033:
            return
        if not self._pose_changed(transforms):
            return
        self._prev_pose = {link: world.copy() for link, world in transforms.items()}
        self._last_request = now
        self.update()

    def _pose_changed(self, transforms: dict[str, np.ndarray]) -> bool:
        """任意一根连杆（含夹爪手指）动了就要重绘。

        以前只比 gripper_end，结果夹爪两指是它的子节点，纯开合时末端位姿不变，
        屏幕就一直不刷新 —— 看起来就是“夹爪跟不上手”。
        """
        previous = self._prev_pose
        if previous is None:
            return True
        for link, world in transforms.items():
            old = previous.get(link)
            if old is None:
                return True
            if float(np.abs(world[:3, 3] - old[:3, 3]).max()) > 0.0003:
                return True
            if float(np.abs(world[:3, :3] - old[:3, :3]).max()) > 0.0015:
                return True
        return len(transforms) != len(previous)

    def _screen_basis(self) -> tuple[QVector3D, QVector3D]:
        """当前视角的屏幕右方向 / 上方向（世界坐标），右键平移用。"""
        yaw = math.radians(self._yaw)
        pitch = math.radians(self._pitch)
        forward = QVector3D(
            -math.sin(yaw) * math.cos(pitch),
            math.cos(yaw) * math.cos(pitch),
            -math.sin(pitch),
        )
        world_up = QVector3D(0.0, 0.0, 1.0)
        right = QVector3D.crossProduct(forward, world_up).normalized()
        up = QVector3D.crossProduct(right, forward).normalized()
        return right, up

    def mousePressEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.MouseButton.LeftButton:
            self._panning = False
            self._last_pos = event.position()
        elif event.button() == Qt.MouseButton.RightButton:
            self._panning = True
            self._last_pos = event.position()

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        if self._last_pos is None:
            return
        pos = event.position()
        delta = pos - self._last_pos
        self._last_pos = pos
        # 快速拖动时单帧位移可能很大（鼠标跳到窗口外/事件积压），限幅避免视角猛地翻转
        dx = max(-40.0, min(40.0, delta.x()))
        dy = max(-40.0, min(40.0, delta.y()))
        if self._panning:
            # 右键拖动：平移视角中心（屏幕像素 → 世界距离按当前观察距离换算）
            scale = self._distance * 0.0016
            right, up = self._screen_basis()
            self._center = self._center - right * (dx * scale) + up * (dy * scale)
            self.update()
            return
        self._yaw = (self._yaw - dx * 0.45) % 360.0
        self._pitch = max(-85.0, min(85.0, self._pitch + dy * 0.45))
        self.update()

    def leaveEvent(self, event) -> None:  # noqa: N802
        # 鼠标移出控件时清掉锚点，回来不会因为坐标差过大而乱转
        self._last_pos = None
        self._panning = False
        super().leaveEvent(event)

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        self._last_pos = None
        self._panning = False

    def mouseDoubleClickEvent(self, event) -> None:  # noqa: N802
        # 双击复位：视角回默认，平移归零
        if event.button() == Qt.MouseButton.LeftButton:
            self._yaw = -45.0
            self._pitch = 22.0
            self._distance = 0.95
            self._center = QVector3D(0.0, 0.0, 0.25)
            self.update()

    def wheelEvent(self, event) -> None:  # noqa: N802
        factor = 0.92 if event.angleDelta().y() > 0 else 1.08
        self._distance = max(0.4, min(4.0, self._distance * factor))
        self.update()
