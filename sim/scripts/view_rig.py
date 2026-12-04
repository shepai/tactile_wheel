"""Watch the wheel press and roll over a 3D-printed texture on the X/Z rig.

python scripts/view_rig.py --texture 3 --material tpu_95a --depth 2 --speed 20
"""
import argparse
import time

from tactile_wheel_sim import MATERIALS, TEXTURE_NAMES, RigScene, WheelConfig


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--texture", default="3", help="0-19, 'flat', or a path to an STL")
    ap.add_argument("--material", default="tpu_95a", choices=sorted(MATERIALS))
    ap.add_argument("--geometry", default="tpu", choices=["tpu", "silicone_cast"])
    ap.add_argument("--pads", type=int, default=7, choices=[1, 7])
    ap.add_argument("--depth", type=float, default=2.0, help="press depth, mm")
    ap.add_argument("--speed", type=float, default=20.0, help="roll speed, mm/s")
    ap.add_argument("--passive", action="store_true", help="motor off, ball free-rolls")
    a = ap.parse_args()
    tex = int(a.texture) if a.texture.isdigit() else a.texture
    cfg = WheelConfig.make(a.material, a.geometry, pad_spheres=a.pads)
    sc = RigScene(cfg, texture=tex)
    print("texture:", TEXTURE_NAMES[tex] if isinstance(tex, int) else tex)
    print("skin:", {k: v for k, v in sc.skin.info.items() if k in
                    ("n_nodes", "k_point_band", "mass_scale", "membrane_scale")})
    sc.sensor.set_passive(a.passive)
    v = sc.launch_viewer()
    dt, depth, speed = cfg.timestep, a.depth / 1e3, a.speed / 1e3
    x0, t, k = -0.05, 0.0, 0
    sc.reset(); sc.data.qpos[sc.jx] = x0; sc.set_xz(x0, 0); sc.forward()
    while v.is_running():
        t0 = time.time()
        phase = t % 8.0
        if phase < 1.0:
            x, z, w = x0, sc.z_for_depth(depth) * phase, 0.0
        elif phase < 6.0:
            x, z, w = x0 + speed * (phase - 1.0), sc.z_for_depth(depth), speed / (cfg.geometry.ball_r - depth)
        else:
            x, z, w = x0 + speed * 5.0, sc.z_for_depth(depth) * min(max(7.0 - phase, 0.0), 1.0), 0.0
        sc.set_xz(x, z)
        if not a.passive:
            sc.sensor.set_wheel_speed(w)
        sc.step(40)
        t += 40 * dt
        k += 1
        if k % 25 == 0:
            print(f"t={t:5.2f}s  x={sc.gantry()[0]*1e3:6.1f}mm  Fz={sc.normal_force():6.2f}N  "
                  f"Fx={sc.drag_force():6.2f}N  max indent={-sc.sensor.node_displacement()[:, 2].min()*1e3:4.2f}mm")
        v.sync()
        time.sleep(max(0.0, 40 * dt - (time.time() - t0)))


if __name__ == "__main__":
    main()
