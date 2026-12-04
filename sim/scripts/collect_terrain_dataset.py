"""Drive the rover across `mixed` terrain strips and log tactile + IMU with per-step
terrain labels (for terrain classification).

python scripts/collect_terrain_dataset.py --out data/sim_terrain --episodes 10
"""
import argparse
import os
import time

import numpy as np

from tactile_wheel_sim import MATERIALS
from tactile_wheel_sim.envs import TactileRoverEnv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="data/sim_terrain")
    ap.add_argument("--episodes", type=int, default=5)
    ap.add_argument("--material", default="tpu_95a", choices=sorted(MATERIALS))
    ap.add_argument("--geometry", default="tpu", choices=["tpu", "silicone_cast"])
    ap.add_argument("--speed", type=float, default=0.5, help="fraction of max wheel speed")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    env = TactileRoverEnv("terrain_classify", material=a.material, geometry=a.geometry, seed=a.seed)
    for ep in range(a.episodes):
        t0 = time.time()
        obs, info = env.reset(seed=a.seed + ep)
        log = {"markers_2d": [], "node_disp": [], "touch": [], "imu": [], "wheels": [],
               "label": [], "x": []}
        done = False
        while not done:
            act = np.array([a.speed, a.speed]) + np.random.default_rng().normal(0, 0.05, 2)
            obs, r, term, trunc, info = env.step(act)
            done = term or trunc
            for k in ("markers_2d", "node_disp", "touch"):
                log[k].append(np.stack([w[k] for w in obs["tactile"]]))
            log["imu"].append(obs["imu"]); log["wheels"].append(obs["wheels"])
            log["label"].append(-1 if info["terrain_label"] is None else info["terrain_label"])
            log["x"].append(info["position"][0])
        names = env.scene.terrain.label_names
        np.savez_compressed(os.path.join(a.out, f"{a.material}_ep{ep:03d}.npz"),
                            **{k: np.asarray(v) for k, v in log.items()}, label_names=np.array(names))
        print(f"episode {ep}: {len(log['x'])} steps, {time.time() - t0:.0f}s, "
              f"terrains seen {sorted({names[l] for l in log['label'] if l >= 0})}")


if __name__ == "__main__":
    main()
