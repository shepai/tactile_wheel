"""Physics tests (need `pip install mujoco`). Run: pytest -q tests/test_mujoco.py -s"""
import os

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from tactile_wheel_sim import RigScene, RoverScene, WheelConfig  # noqa: E402
from tactile_wheel_sim.protocols import press_and_roll, press_curve  # noqa: E402


@pytest.fixture(scope="module")
def rig():
    return RigScene(WheelConfig(), texture="flat")


def test_rig_compiles_and_settles(rig):
    rig.reset()
    rig.step(int(0.2 / rig.cfg.timestep))
    assert np.isfinite(rig.data.qpos).all()
    assert abs(rig.normal_force()) < 1.0          # not touching yet, gravity compensated
    assert np.abs(rig.sensor.node_displacement()).max() < 1e-4


def test_press_force_rises_with_depth(rig):
    d, F, _ = press_curve(rig, depths=np.array([0.0005, 0.0015, 0.003, 0.005]))
    print("\npress depth (mm) vs force (N):", list(zip(d * 1e3, F.round(2))))
    assert np.all(np.diff(F) > 0)
    assert F[-1] > 2.0
    disp = rig.sensor.node_displacement()[:, 2]
    bottom = rig.sensor.markers_3d()[:, 1].argmax()        # +y = towards the ground
    assert disp[bottom] < -1e-4                             # pushed in at the contact
    assert disp.min() > -0.006


def test_markers_bottom_of_image(rig):
    rig.press(0.003)
    rig.step(int(0.2 / rig.cfg.timestep))
    uv = rig.sensor.markers_2d(480)
    t = rig.sensor.touch()
    assert t.sum() > 0
    touching = t > 0.05 * t.max()
    assert np.nanmean(uv[touching, 1]) > 240               # contact in the lower half


def test_rolling_tracks_and_low_slip(rig):
    out = press_and_roll(rig, depth=0.002, speed=0.02, distance=0.04, record_hz=50)
    roll = out["phase"] == 3
    assert np.isfinite(out["normal_force"]).all()
    assert out["x"][roll][-1] - out["x"][roll][0] > 0.03
    assert np.mean(out["wheel_speed"][roll][5:]) > 0.1


def test_texture_changes_contact(rig):
    sig = []
    for tid in (0, 3):
        rig.set_texture(tid)
        rig.reset()
        rig.press(0.002)
        rig.step(int(0.3 / rig.cfg.timestep))
        sig.append(rig.sensor.touch().copy())
    rig.set_texture("flat")
    assert not np.allclose(sig[0], sig[1])


@pytest.mark.parametrize("material,geometry", [("ecoflex_00_30", "tpu"), ("dragonskin_30", "silicone_cast")])
def test_other_materials_run(material, geometry):
    sc = RigScene(WheelConfig.make(material, geometry, pad_spheres=1), texture="flat")
    d, F, _ = press_curve(sc, depths=np.array([0.001, 0.003]))
    assert np.isfinite(F).all() and F[1] > F[0]


def test_rover_drives_forward():
    sc = RoverScene(WheelConfig(pad_spheres=1), terrain="flat", terrain_size=(3, 2))
    sc.reset()
    sc.step(int(0.3 / sc.cfg.timestep))
    x0 = sc.base_pose()[0][0]
    sc.drive(5.0, 5.0)
    sc.step(int(2.0 / sc.cfg.timestep))
    p, q = sc.base_pose()
    print("\nrover moved", p[0] - x0, "m in 2 s")
    assert p[0] - x0 > 0.3
    assert abs(p[1]) < 0.1
    assert sum(s.touch().sum() for s in sc.sensors) > 5.0


@pytest.mark.skipif(os.environ.get("MUJOCO_GL") is None and os.environ.get("DISPLAY") is None,
                    reason="no OpenGL (set MUJOCO_GL=egl)")
def test_fisheye_render(rig):
    r = rig.renderer()
    img = rig.sensor.render_fisheye(r, 240)
    assert img.shape == (240, 240, 3)
    assert img.max() > 128              # white markers visible


def test_interior_image_deforms(rig):
    pytest.importorskip("cv2")
    rig.reset(); rig.forward()
    a = rig.sensor.interior_image(240).astype(float)
    rig.press(0.004)
    rig.step(int(0.3 / rig.cfg.timestep))
    b = rig.sensor.interior_image(240).astype(float)
    assert np.abs(a - b)[120:].mean() > np.abs(a - b)[:60].mean()   # change is at the bottom
