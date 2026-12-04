"""Scripted rig motions that mirror the real X/Z rig experiments."""
from __future__ import annotations

import numpy as np


def press_and_roll(scene, depth=0.002, speed=0.02, distance=0.08, slip=0.0,
                   wheel="driven", record_hz=100, settle=0.15, press_time=0.4, hold=0.25,
                   images=False, renderer=None, image_size=240, x_start=None,
                   interior_images=False):
    """Press the ball ``depth`` m into the bed, roll it ``distance`` m along +x at
    ``speed`` m/s, then lift. Returns a dict of time series sampled at ``record_hz``.

    wheel="driven": the motor turns the ball at (1 + slip) * speed / r_rolling, so
                    slip = 0 rolls cleanly and slip != 0 makes it skid;
    wheel="passive": motor off, the ball free-rolls (dragged by the gantry).
    images=True records OpenGL fisheye renders; interior_images=True records the
    software render of the pockets, ribs and markers (no OpenGL, needs OpenCV).
    """
    sc, s, cfg = scene, scene.sensor, scene.cfg
    dt = cfg.timestep
    sub = max(1, round(1 / (record_hz * dt)))
    x0 = -distance / 2 if x_start is None else x_start
    sc.reset()
    sc.data.qpos[sc.jx] = x0
    sc.set_xz(x0, 0.0)
    sc.forward()
    s.set_passive(wheel == "passive")
    r_roll = cfg.geometry.ball_r - depth
    t_roll = distance / speed
    phases = [("settle", settle), ("press", press_time), ("hold", hold), ("roll", t_roll),
              ("lift", press_time)]
    rec = {k: [] for k in ("t", "phase", "x", "z", "normal_force", "drag_force", "wheel_speed",
                           "motor_torque", "markers_2d", "markers_3d", "node_disp", "touch")}
    if images:
        rec["image"] = []
        renderer = renderer or sc.renderer()
    if interior_images:
        rec["interior_image"] = []
    t = 0.0
    z_press = sc.z_for_depth(depth)
    for k, (name, T) in enumerate(phases):
        n = max(1, int(round(T / (sub * dt))))
        for i in range(n):
            f = (i + 1) / n
            if name == "settle":
                x, z, w = x0, 0.0, 0.0
            elif name == "press":
                x, z, w = x0, f * z_press, 0.0
            elif name == "hold":
                x, z, w = x0, z_press, 0.0
            elif name == "roll":
                x, z, w = x0 + f * distance, z_press, (1 + slip) * speed / r_roll
            else:
                x, z, w = x0 + distance, (1 - f) * z_press, 0.0
            sc.set_xz(x, z)
            if wheel != "passive":
                s.set_wheel_speed(w)
            sc.step(sub)
            t += sub * dt
            gx, gz = sc.gantry()
            rec["t"].append(t); rec["phase"].append(k)
            rec["x"].append(gx); rec["z"].append(gz)
            rec["normal_force"].append(sc.normal_force()); rec["drag_force"].append(sc.drag_force())
            rec["wheel_speed"].append(s.wheel_speed() * s.forward_sign)
            rec["motor_torque"].append(s.motor_torque() * s.forward_sign)
            rec["markers_2d"].append(s.markers_2d(image_size)); rec["markers_3d"].append(s.markers_3d())
            rec["node_disp"].append(s.node_displacement()); rec["touch"].append(s.touch())
            if images:
                rec["image"].append(s.render_fisheye(renderer, image_size))
            if interior_images:
                rec["interior_image"].append(s.interior_image(image_size))
    out = {k: np.asarray(v) for k, v in rec.items()}
    out["phase_names"] = np.array([p for p, _ in phases])
    return out


def press_curve(scene, depths=np.linspace(0, 0.006, 13), settle=0.25, x=0.0):
    """Quasi-static normal force vs press depth on whatever is on the bed."""
    sc = scene
    sc.reset()
    sc.data.qpos[sc.jx] = x
    sc.set_xz(x, 0.0)
    sc.forward()
    n = int(settle / sc.cfg.timestep)
    F, Z = [], []
    for d in depths:
        sc.press(d, x)
        sc.step(n)
        F.append(sc.normal_force())
        Z.append(sc.gantry()[1])
    return np.asarray(depths), np.asarray(F), np.asarray(Z)
