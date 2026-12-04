# tactile_wheel_sim: MuJoCo simulation of the tactile tread ball

A MuJoCo model of the ball from this repo: a soft tread ball turning around a still wide-angle camera at its centre. It comes with two scenes:

* **Rig:** an X/Z gantry rolls and presses the wheel over the 3D-printed textures from [shepai/3D-textures](https://github.com/shepai/3D-textures). It works like the Arduino X/Z rig.
* **Rover:** a robot on tactile ball wheels drives over procedural terrains (bumps, gravel, steps, stairs, ramps, sand, ice, texture patchwork, mixed strips).

By default the skin has the **printed TPU ball's thickness**: a 3.5 mm shell with 2.1 mm triangle panels in the flex band. The material is set separately, so you can give that geometry **TPU or silicone** properties. The 10 mm cast silicone ball is also available.

> **Status:** the NumPy parts are tested here: skin layout, stiffness calibration, stability, textures, terrains, fisheye maps and XML generation (`tests/test_offline.py`, 31 tests). The MuJoCo physics has **not been run yet**, because MuJoCo couldn't be installed where this was written. Run `pytest tests/test_mujoco.py -s` first, before you trust any numbers. That file covers: compile, settle, the force-depth curve, contact at the bottom of the image, rolling, texture sensitivity, other materials, the rover driving, and fisheye rendering.

## Install

```bash
cd sim
pip install -e ".[gym,test]"        # numpy, scipy, mujoco>=3.1, gymnasium, pytest
pytest -q tests/test_offline.py     # no MuJoCo needed
pytest -q tests/test_mujoco.py -s   # physics; MUJOCO_GL=egl for headless rendering
```

## Quick start

```python
from tactile_wheel_sim import RigScene, RoverScene, WheelConfig
from tactile_wheel_sim.protocols import press_and_roll

cfg = WheelConfig.make("tpu_95a")                 # TPU thickness + TPU 95A
# cfg = WheelConfig.make("dragonskin_30")         # TPU thickness, silicone properties
# cfg = WheelConfig.make("dragonskin_10", "silicone_cast")   # the 10 mm cast ball

rig = RigScene(cfg, texture=3)                    # 3 = z3_surface.stl (square wave)
rec = press_and_roll(rig, depth=0.002, speed=0.02, distance=0.08)
rec["markers_2d"]     # (T, N, 2) fisheye pixel positions of every marker
rec["node_disp"]      # (T, N, 3) skin displacement per marker (x roll, y across, z normal)
rec["touch"]          # (T, N) contact force per marker
rec["normal_force"]   # (T,) Z-axis load, like the rig's load cell

rover = RoverScene(WheelConfig.make("tpu_95a", pad_spheres=1), terrain="mixed")
rover.reset(); rover.drive(5.0, 5.0); rover.step(8000)
[s.touch().sum() for s in rover.sensors]          # load on each wheel
```

Viewers: `python scripts/view_rig.py --texture 3` and `python scripts/view_rover.py --terrain mixed`.

## What is modelled, and where it comes from

| Real part | In the sim | Source |
|---|---|---|
| Ball Ø150, cut 50 mm behind centre, front opening at 58 mm | rigid back rim and front roof on the hub; compliant shell between them | `tpu_tread_ball.scad` |
| Flex band: ~300 triangular pockets, ~200 markers on the rib crossings | 198 skin nodes on exactly those rib crossings (same lattice formula) | `.scad` `band_nodes` |
| ~190 markers elsewhere, 7 mm Fibonacci spacing | 188 nodes at the same points | `.scad` `marker_pts` |
| 20 chevron grooves (TPU 1.2 mm, silicone 3 mm deep) | contact pads that land in a groove are recessed by the groove depth | `.scad` `chevron()` |
| Hub, Ø127 cup, ring gear, axle, motor gearbox | your `stl/` parts as visual meshes, placed as in the .scad assembly (hub and ring gear turn; axle parts stay still); hub on a hinge (velocity servo, torque limit); cup and gearbox as hidden collision shapes | `tactile_ball_drive.scad`, `stl/` |
| Chevron tread on the outside | a tyre mesh with the 20 grooves cut in, deforming with the skin | `.scad` `grooves()` |
| Camera at the ball centre, looking out along the axle, never turning | cameras on the still drive body; 220° equidistant fisheye | README §3 |
| Inside: 308 triangular pockets with 2 mm ribs, dimple markers on the rib crossings, 45° front roof, snap-in cap, back rim ledge and flange | a skinned interior mesh that deforms with the nodes, plus emissive marker dots (see below) | `.scad` `flex_pockets()`, `cavity_2d()` |
| 3D-printed texture blocks, 7 mm tall | heightfields computed from the same `Generator.py` equations | 3D-textures |

### The skin

Each marker is a body on the turning hub with three slide joints: radial, plus two tangential (x = rolling direction, y = across).

* **Bending:** each node has a radial spring, and fixed tendons couple neighbouring radial joints. These are solved so that pressing on any node gives **Reissner's thin-shell point stiffness** for the chosen material and local thickness, k = 4Et² / (R√(3(1−ν²))), and so the dent spreads over the shell's bending length √(Rt)/(3(1−ν²))^¼. `test_point_stiffness_matches_reissner` checks this to 1%.
* **Stretch:** spatial tendons run along every lattice edge with k = (√3/2)·E·t, the triangular-lattice equivalent of a sheet.
* **Stability:** explicit springs need ω_max·dt < 2. The build raises node inertia with joint *armature* (up to 16×, which adds no weight). If that isn't enough, it softens only the membrane. Whatever it applied is in `scene.skin.info`.
* **Contact:** each node carries 1 or 7 small spheres (`pad_spheres`) on the outer surface, recessed in the grooves. The real ball's 12 mm triangle panels flex as units, so node-level contact resolution is close to the real skin's.

Computed skin values (`pad_spheres` doesn't change them):

| material | geometry | point stiffness, band (N/mm) | outside band (N/mm) | inertia scale | membrane kept |
|---|---|---|---|---|---|
| tpu_95a | tpu (default) | 4.01 | 11.24 | 16 | 12 % |
| tpu_85a | tpu | 1.85 | 5.19 | 16 | 25 % |
| dragonskin_30 | tpu | 0.16 | 0.44 | 6.0 | 100 % |
| dragonskin_10 | tpu | 0.04 | 0.12 | 1.6 | 100 % |
| ecoflex_00_30 | tpu | 0.02 | 0.05 | 1.0 | 100 % |
| dragonskin_10 | silicone_cast | 0.98 | 0.98 | 1.8 | 100 % |
| dragonskin_30 | silicone_cast | 3.78 | 3.78 | 7.0 | 100 % |

A silicone skin at TPU thickness is about 25–200× softer than TPU. On the rig that is fine (Z is position-controlled). On the rover it will flatten under the robot's weight, which is presumably what would happen to a real 3.5 mm silicone shell too. For a rover with a silicone skin, use `silicone_cast` or a thicker `wall`.

Material values (`materials.py`) are approximate datasheet numbers. The silicone moduli are estimated from Smooth-On's 100 % modulus with a neo-Hookean fit. To fit your ball, run `scripts/press_calibration.py` and compare it with a load-cell press of the real ball on the rig. Then adjust `Material(youngs=..., damping_ratio=..., friction=...)`, or `BallGeometry(wall=..., band_thickness=...)`:

```python
from tactile_wheel_sim import WheelConfig, BallGeometry, MATERIALS
cfg = WheelConfig(geometry=BallGeometry.tpu(band_thickness=0.0018),
                  material=MATERIALS["tpu_95a"].with_(youngs=22e6, friction=0.7))
```

### What it looks like

![OpenSCAD section next to the simulation model](images/compare_openscad_vs_sim.png)

The simulated wheel is drawn from the same parts as the OpenSCAD design:

* **Drive:** your `stl/` meshes, in their assembled positions.
* **Tyre:** the outside, with the chevron tread.
* **Interior:** the triangle-pocket band and markers, the roof and the front cap.

In the MuJoCo viewer the contact spheres are in geom group 3 (hidden; press `3` to show them), the drive parts are in group 2, and the tyre and interior are skins that bend with the simulated skin. `stl/camera_mount.stl` in the repo is the sideways-camera export (`cam_tilt = 90`). The sim's camera looks out along the axle (`cam_tilt = 0`), so a simple mount is drawn instead.

You can check the model without MuJoCo or OpenGL using `tactile_wheel_sim.preview`:

```python
from tactile_wheel_sim import WheelConfig
from tactile_wheel_sim.preview import render_cutaway, render_inside
img = render_cutaway(WheelConfig())              # section like images/tpu_on_drive.png
img = render_inside(rig.cfg, rig.skin, node_disp=rig.sensor.node_displacement())  # deformed, from the camera spot
```

### Inside of the ball

![Inside the ball from the camera position, at rest and pressed 4 mm](images/inside_view_rest_vs_pressed.png)

![What the still 220° fisheye camera sees (software render)](images/interior_view.png)

The interior follows `tpu_tread_ball.scad`:

* **Flex band:** the 308 triangular pockets from the .scad's `band_tris`. Each one is inset by half a rib width (`rib_w` = 2 mm) and floored at `ball_r − band_thickness`, which is 1.4 mm deep.
* **Markers:** the painted dimples sit on the rib tops at `r_in`.
* **Front:** the 45° roof and the snap-in cap.
* **Back:** the ledge onto the thick rim, then the flange and hub floor.

In the band, every node is a rib crossing and every pocket is a triangle of three nodes. Pocket corners and floors are blended from those three nodes, so they move with the panel the way the real pockets do. In MuJoCo the interior is three `<skin>` meshes (ribs and wall, pockets, caps), so the OpenGL fisheye render shows it. `sensor.interior_image()` draws the same deformed mesh with OpenCV, so you get the pattern without OpenGL.

Colours are `WheelConfig(inner_rgba=..., pocket_rgba=..., cap_rgba=..., marker_rgba=...)`. Pockets default to slightly darker than the ribs, as they look under an LED next to the lens. Set both to the same value for pure geometry shading. The silicone cast ball (`flex_pockets=False`) has a smooth inside.

## Sensor outputs (`scene.sensor` / `scene.sensors[i]`)

All of these are in the **still camera frame** (OpenCV: +z out along the axle, +x right, +y down; the ground is at the bottom of the image). Markers sweep around the image as the ball turns, as they do on the real wheel.

| method | shape | meaning |
|---|---|---|
| `markers_2d(size)` | (N,2) | fisheye pixels (equidistant, 220° default); NaN outside the view |
| `markers_3d()` / `marker_displacement_3d()` | (N,3) | marker positions / displacement from rest at the current wheel angle |
| `node_displacement()` | (N,3) | skin displacement in each node's frame (x roll, y across, z normal) |
| `touch()` | (N,) | normal contact force per node (MuJoCo touch sensors) |
| `contact_forces()` | (N,3) | normal + shear force per node |
| `render_fisheye(renderer)` | (H,W,3) | rendered image from inside the ball: five 90° cube faces remapped to a fisheye. Needs OpenGL (`MUJOCO_GL=egl`) |
| `interior_image(size)` | (H,W,3) | software fisheye render of the deformed pockets, ribs and markers. No OpenGL; needs OpenCV |
| `interior_vertices_3d()` | (V,3) | the deformed interior mesh in the camera frame |
| `marker_dot_image()` | (H,W) | cheap TacTip-style dot image, no OpenGL needed |
| `wheel_angle/speed`, `motor_torque` | | drive state |

## Tasks

`tactile_wheel_sim.envs` (Gymnasium API; it works without Gymnasium too, just without spaces):

* `TactileWheelRigEnv(task="press" | "roll" | "explore")`. The action is [x speed, z speed, wheel speed]. Each episode picks a texture, a random pattern offset/rotation and a friction scale. `info` has `texture_id`, `normal_force`, `slip_velocity`. Set `tactile_image=True` to add OpenGL fisheye images, or `"software"` for the OpenCV interior render.
* `TactileRoverEnv(task="traverse" | "terrain_classify")`. The action is left/right wheel speed. Observations are tactile per wheel, IMU and wheel state. `terrain_classify` uses `mixed` strips, with the ground-truth label in `info` at every step.

Datasets:

* `scripts/collect_texture_dataset.py` sweeps texture × material × depth × speed × slip, like the rig sweeps. Texture ids match `objects/z{i}_surface.stl`, so sim and real labels line up. `--images` adds OpenGL fisheye frames; `--interior-images` adds the OpenCV interior render.
* `scripts/collect_terrain_dataset.py` records rover runs over mixed terrain with per-step labels.

Textures: ids 0–18 are the 19 STLs in `3D-textures/Generator/objects`. Id 19 (`z21_coral`) is in `Generator.py` but has no STL yet. `RigScene.set_texture("path/to/any.stl")` loads your own block or a 3D scan, and `"flat"` gives a smooth bed.

## Performance knobs

The physics speed hasn't been measured yet. If it's slow:

* `pad_spheres=1` (7 is the default on the rig, 1 on the rover): far fewer contacts;
* `visual_tyre=False` or a smaller `tyre_az`: the tread tyre is a ~18k-vertex skin per wheel (looks only, no effect on physics);
* `RigScene(bed_res=1e-3)`: coarser texture heightfield, so fewer contacts per pad (0.5 mm resolves the 6.3 mm-period patterns; 1 mm smooths the square-wave edges);
* `outer_nodes=False`: only the flex band is compliant (~200 nodes instead of ~390);
* `timestep`: larger steps need more inertia scaling or a softer membrane (applied automatically, and reported in `skin.info`).

## Assumptions to check

* **Rover layout:** the robot isn't described in the repo, so `layout="diff"` (two tactile wheels + caster) and `"skid4"` are parametric guesses. Set `half_track` and `chassis_mass` in `RoverScene(...)`.
* **Motor:** velocity servo, 2 N·m limit, 12 rad/s. Set `WheelConfig(motor_torque=..., motor_kv=..., max_wheel_speed=...)` to your gearbox.
* **Rig gravity:** the rig cancels gravity on the moving parts (`gravcomp`), so the Z force reads like a tared load cell.
* **Rigid regions:** the front roof (TPU ball) and the back rim are rigid.
* **Friction:** MuJoCo takes the larger friction of two touching geoms. Pads are near-frictionless, and the ground/texture friction is set to the material's friction × the surface multiplier.
* **Mixed terrain:** a single heightfield, so one friction value for all its strips.

## Files

```
tactile_wheel_sim/
  materials.py   geometry (from the .scad files) and material presets; Reissner helpers
  skin.py        node layout, connectivity, stiffness calibration, stability scaling
  builder.py     MJCF for a wheel module, the rig and the rover
  scenes.py      RigScene / RoverScene: compile, heightfields, controls
  sensor.py      TactileWheelSensor readouts and fisheye rendering
  fisheye.py     equidistant projection, cubemap -> fisheye remap
  interior.py    pockets, ribs, roof, cap and rim as a skinned mesh
  visuals.py     tread tyre, drive STLs (assets/), gearbox and camera stand-ins
  preview.py     software renderer: section and inside views, no OpenGL
  textures.py    3D-textures surfaces (exact port of Generator.py), STL rasteriser
  terrains.py    terrain generators
  protocols.py   scripted press-and-roll sweeps, force-depth curves
  envs.py        Gymnasium environments
scripts/         viewers, dataset collection, press calibration
tests/           test_offline.py (NumPy only), test_mujoco.py (physics)
```
