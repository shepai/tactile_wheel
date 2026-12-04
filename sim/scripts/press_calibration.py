"""Force-vs-depth curves on a flat bed for each material, to compare with the real
ball on the rig's load cell (and to tune Material values until they match).

python scripts/press_calibration.py --materials tpu_95a tpu_85a dragonskin_30
"""
import argparse

import numpy as np

from tactile_wheel_sim import MATERIALS, RigScene, WheelConfig
from tactile_wheel_sim.protocols import press_curve


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--materials", nargs="*", default=["tpu_95a", "tpu_85a"], choices=sorted(MATERIALS))
    ap.add_argument("--geometry", default="tpu", choices=["tpu", "silicone_cast"])
    ap.add_argument("--max-depth", type=float, default=5.0, help="mm")
    ap.add_argument("--csv", default=None)
    a = ap.parse_args()
    depths = np.linspace(0, a.max_depth / 1e3, 11)
    rows = []
    for m in a.materials:
        sc = RigScene(WheelConfig.make(m, a.geometry, pad_spheres=7), texture="flat")
        d, F, _ = press_curve(sc, depths)
        print(f"\n{m} ({a.geometry}): point stiffness band {sc.skin.info['k_point_band']:.0f} N/m")
        for di, fi in zip(d, F):
            print(f"  {di * 1e3:5.2f} mm  {fi:7.2f} N")
            rows.append((m, di, fi))
    if a.csv:
        with open(a.csv, "w") as f:
            f.write("material,depth_m,force_N\n")
            f.writelines(f"{m},{d:.6f},{F:.5f}\n" for m, d, F in rows)


if __name__ == "__main__":
    main()
