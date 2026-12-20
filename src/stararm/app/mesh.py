"""STL -> OBJ 转换（带缓存），给 Qt3D 的 QMesh 用。"""

from __future__ import annotations

import struct
from pathlib import Path

CACHE_DIR_NAME = "obj"


def _read_binary_stl(path: Path) -> tuple[list[tuple[float, float, float]], list[tuple[int, int, int]]]:
    data = path.read_bytes()
    if len(data) < 84:
        raise ValueError(f"{path} 不是有效的 STL")

    (count,) = struct.unpack_from("<I", data, 80)
    expected = 84 + count * 50
    if expected > len(data):
        raise ValueError(f"{path} 尺寸不匹配（可能是 ASCII STL）")

    verts: list[tuple[float, float, float]] = []
    faces: list[tuple[int, int, int]] = []
    offset = 84
    for _ in range(count):
        # 跳过法线 12 字节
        v = struct.unpack_from("<9f", data, offset + 12)
        offset += 50
        base = len(verts)
        verts.extend([(v[0], v[1], v[2]), (v[3], v[4], v[5]), (v[6], v[7], v[8])])
        faces.append((base + 1, base + 2, base + 3))
    return verts, faces


def stl_to_obj(stl_path: Path, cache_dir: Path | None = None) -> Path:
    """把 STL 转成 OBJ 并缓存，返回 OBJ 路径。"""
    stl_path = Path(stl_path)
    cache_dir = cache_dir or (stl_path.parent.parent / CACHE_DIR_NAME)
    cache_dir.mkdir(parents=True, exist_ok=True)
    obj_path = cache_dir / (stl_path.stem + ".obj")

    if obj_path.exists() and obj_path.stat().st_mtime >= stl_path.stat().st_mtime:
        return obj_path

    verts, faces = _read_binary_stl(stl_path)
    lines = [f"# converted from {stl_path.name}", f"o {stl_path.stem}"]
    lines.extend(f"v {x:.6f} {y:.6f} {z:.6f}" for x, y, z in verts)
    lines.extend(f"f {a} {b} {c}" for a, b, c in faces)
    obj_path.write_text("\n".join(lines) + "\n", encoding="ascii")
    return obj_path
