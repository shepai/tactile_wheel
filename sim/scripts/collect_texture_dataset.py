"""Simulated version of the rig texture dataset: press + roll sweeps over every texture.

Each trial is saved as one .npz with time series (markers_2d, markers_3d, node_disp,
touch, normal/drag force, wheel speed, gantry x/z, optional fisheye images) and labels
(texture_id, texture_name, material, depth, speed, slip). Texture ids are the same as
3D-textures/Generator/objects/z{i}_surface.stl, so sim and real labels line up.

python scripts/collect_texture_dataset.py --out data/sim_textures \
    --materials tpu_95a dragonskin_30 --depths 1 2 3 --speeds 10 20 --repeats 2
"""
import argparse
import itertools
import json
import os
import time

import numpy as np

from tactile_wheel_sim import MATERIALS, N_TEXTURES, TEXTURE_NAMES, RigScene, WheelConfig
from tactile_wheel_sim.protocols import press_and_roll


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="data/sim_textures")
    ap.add_argument("--textures", type=int, nargs="*", default=list(range(N_TEXTURES)))
    ap.add_argument("--materials", nargs="*", default=["tpu_95a"], choices=sorted(MATERIALS))
    ap.add_argument("--geometry", default="tpu", choices=["tpu", "silicone_cast"])
    ap.add_argument("--depths", type=float, nargs="*", default=[1.0, 2.0, 3.0], help="mm")
    ap.add_argument("--speeds", type=float, nargs="*", default=[20.0], help="mm/s")
    ap.add_argument("--slips", type=float, nargs="*", default=[0.0])
    ap.add_argument("--distance", type=float, default=80.0, help="roll distance, mm")
    ap.add_argument("--wheel", default="driven", choices=["driven", "passive"])
    ap.add_argument("--repeats", type=int, default=1, help="random pattern offsets per setting")
    ap.add_argument("--pads", type=int, default=7, choices=[1, 7])
    ap.add_argument("--hz", type=float, default=100)
    ap.add_argument("--images", action="store_true", help="also render fisheye images (needs OpenGL)")
    ap.add_argument("--interior-images", action="store_true",
                    help="also save software-rendered images of the pockets/ribs/markers (no OpenGL)")
    ap.add_argument("--image-size", type=int, default=240)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rng = np.random.default_rng(a.seed)
    for mat in a.materials:
        cfg = WheelConfig.make(mat, a.geometry, pad_spheres=a.pads)
        sc = RigScene(cfg)
        renderer = sc.renderer() if a.images else None
        with open(os.path.join(a.out, f"skin_{mat}.json"), "w") as f:
            json.dump({k: (v if not isinstance(v, np.generic) else v.item())
                       for k, v in sc.skin.info.items()}, f, indent=1)
        np.savez(os.path.join(a.out, f"skin_{mat}_layout.npz"), rest_markers=sc.skin.marker_positions(),
                 region=sc.skin.region, edges=sc.skin.edges)
        for tid, d, v, slip, rep in itertools.product(a.textures, a.depths, a.speeds, a.slips,
                                                       range(a.repeats)):
            name = f"{mat}_t{tid:02d}_d{d:.1f}_v{v:.0f}_s{slip:+.2f}_r{rep}"
            path = os.path.join(a.out, name + ".npz")
            if os.path.exists(path):
                continue
            off = rng.uniform(-np.pi, np.pi, 2) * 1e-3
            rot = rng.uniform(-0.05, 0.05)
            sc.set_texture(tid, offset=off, rotation=rot)
            t0 = time.time()
            rec = press_and_roll(sc, depth=d / 1e3, speed=v / 1e3, distance=a.distance / 1e3,
                                 slip=slip, wheel=a.wheel, record_hz=a.hz, images=a.images,
                                 renderer=renderer, image_size=a.image_size,
                                 interior_images=a.interior_images)
            np.savez_compressed(path, **rec, texture_id=tid, texture_name=TEXTURE_NAMES[tid],
                                material=mat, depth=d / 1e3, speed=v / 1e3, slip=slip,
                                offset=off, rotation=rot)
            print(f"{name}: {time.time() - t0:.1f}s, peak Fz {rec['normal_force'].max():.2f} N")


if __name__ == "__main__":
    main()
