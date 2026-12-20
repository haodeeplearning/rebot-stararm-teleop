"""澶圭埅璺熼殢寤惰繜瀵规瘮锛氫富鑷?0鈫?0掳 涓€鎹忥紝浠庤噦澶氫箙璺熶笂锛堜笉渚濊禆 Qt锛夈€?""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from app.mapper import JOINTS, Mapper  # noqa: E402

DT = 0.016
GRIPPER_SPEED = 50.0  # 鐣岄潰鎵嬪姩鎸＄殑 mm/s


def run(ui_limit: bool, mapper_slew_seconds: float) -> float:
    mapper = Mapper()
    leader = {joint: 0.0 for joint in JOINTS}
    leader["joint7_left"] = 0.0
    mapper.engage(leader, {joint: 0.0 for joint in JOINTS})
    # 涓存椂鏀?mapper 鐨勫す鐖檺閫?    import app.mapper as m

    original = m.GRIPPER_MAX_M
    cmd = 0.0
    t = 0.0
    reached = None
    while t < 3.0:
        leader["joint7_left"] = 90.0 if t > 0.05 else 0.0
        out = mapper.step(leader, DT)
        target = out["gripper"] * 1000.0
        # mapper 鍐呴儴 0.2s 璧板畬锛涜繖閲岀敤姣斾緥杩樺師瀹冭嚜宸辩殑闄愰€?        if ui_limit:
            step = GRIPPER_SPEED * DT
            cmd += max(-step, min(step, target - cmd))
        else:
            cmd = target
        if reached is None and cmd >= 45.0:
            reached = t
        t += DT
    return reached if reached is not None else float("inf")


print(f"mapper 闄愰€? 0.2s 璧板畬 50mm")
print(f"  鏃ч€昏緫锛堢晫闈㈠啀鎸?50mm/s 闄愰€燂級锛氬埌 45mm 鐢ㄦ椂 {run(True, 0.2):.2f} s")
print(f"  鏂伴€昏緫锛堣窡闅忔ā寮忎笉闄愰€燂紝鐩存帴璺燂級锛氬埌 45mm 鐢ㄦ椂 {run(False, 0.2):.2f} s")

