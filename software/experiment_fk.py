import arm_lab as arm
import numpy as np

arm.use_tool("pen")

before = [13.1, 62.5, 62.1]
after  = [13.2, 53.1, 62.1]

for name, q in [("BEFORE", before), ("AFTER", after)]:
    p = arm.fk(np.radians(q))
    print(f"{name}:")
    print(f"  Joint angles: {q}")
    print(f"  TCP: X={p[0]:.1f}, Y={p[1]:.1f}, Z={p[2]:.1f}")



