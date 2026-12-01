import numpy as np, yaml
from generate_world import CAMERAS, camera_calibration

import os
path = os.path.join(os.path.dirname(__file__), "..", "worlds", "camera_calibration.yaml")

# 1. The maths, straight from the functions
for name, x, y, z, tx, ty, tz in CAMERAS:
    K, R, t, H = camera_calibration(x, y, z, tx, ty, tz)

    # aim point should land at the image centre
    p = K @ (R @ np.array([tx, ty, tz]) + t)
    print(name, "aim point ->", np.round(p[:2] / p[2], 2), "(expect 320, 320)")

    # H must agree with the full projection for a floor point (Z = 0)
    X, Y = 1.0, -1.0
    a = K @ (R @ np.array([X, Y, 0.0]) + t); a = a[:2] / a[2]
    b = H @ np.array([X, Y, 1.0]);           b = b[:2] / b[2]
    print("  full projection:", np.round(a, 2), " via H:", np.round(b, 2))

    # H inverse should return the world point
    w = np.linalg.inv(H) @ np.array([b[0], b[1], 1.0])
    print("  back to world:", np.round(w[:2] / w[2], 3), "(expect 1, -1)")

# 2. The yaml file loads and has the right shape

with open(path) as f:
    cal = yaml.safe_load(f)
for name, c in cal["cameras"].items():
    H = np.array(c["H"], dtype=float)
    print(name, "H shape", H.shape, "loaded OK")