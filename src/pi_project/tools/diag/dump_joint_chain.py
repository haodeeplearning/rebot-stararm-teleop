import sys
import numpy as np

sys.path.insert(0, ".")
from app.model import Model

m = Model.from_urdf("assets/rebot_rs/urdf/ReBot_Arm_RS.urdf")
for name, j in m.joints.items():
    xyz = np.round(j.origin[:3, 3], 4)
    axis = np.round(j.axis, 3)
    print(
        name.ljust(16),
        j.parent.rjust(10),
        "->",
        j.child.ljust(20),
        "axis=", axis,
        "xyz=", xyz,
        "limits=", (round(j.lower, 3), round(j.upper, 3)),
    )
