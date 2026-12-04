"""Drive the tactile-wheel rover over a terrain in the MuJoCo viewer.

python scripts/view_rover.py --terrain mixed --material tpu_95a
Keys in the viewer are MuJoCo's own; the rover follows a slow S-curve.
"""
import argparse
import time

import numpy as np

from tactile_wheel_sim import MATERIALS, TERRAIN_NAMES, RoverScene, WheelConfig


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--terrain", default="mixed", choices=TERRAIN_NAMES + ["mixed"])
    ap.add_argument("--material", default="tpu_95a", choices=sorted(MATERIALS))
    ap.add_argument("--geometry", default="tpu", choices=["tpu", "silicone_cast"])
    ap.add_argument("--layout", default="diff", choices=["diff", "skid4"])
    ap.add_argument("--speed", type=float, default=5.0, help="wheel speed, rad/s")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    cfg = WheelConfig.make(a.material, a.geometry, pad_spheres=1)
    sc = RoverScene(cfg, terrain=a.terrain, layout=a.layout, seed=a.seed)
    sc.reset()
    v = sc.launch_viewer()
    t, k = 0.0, 0
    while v.is_running():
        t0 = time.time()
        turn = 0.25 * np.sin(0.4 * t)
        sc.drive(a.speed * (1 - turn), a.speed * (1 + turn))
        sc.step(40)
        t += 40 * cfg.timestep
        k += 1
        if k % 25 == 0:
            p, _ = sc.base_pose()
            lab = sc.terrain.label_at(p[0])
            touch = [s.touch().sum() for s in sc.sensors]
            print(f"t={t:5.2f}s x={p[0]:5.2f} terrain={sc.terrain.label_names[lab] if lab is not None else sc.terrain.name:18s}"
                  f" wheel loads={np.round(touch, 1)} N")
        v.sync()
        time.sleep(max(0.0, 40 * cfg.timestep - (time.time() - t0)))


if __name__ == "__main__":
    main()
