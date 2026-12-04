"""MJCF generation for tactile wheel modules, the X/Z texture rig and the rover.

Module frame (= camera frame, OpenCV convention), origin at the ball centre:
  +z  along the axle, out through the front cap (camera optical axis)
  +x  image right;  +y  image down (points at the ground with the default mounting)
The gearbox face is at z = -gearbox_offset. The hub (and every skin node on it) turns
about +z; the drive body, the axle and the camera do not.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field

import numpy as np

from .fisheye import CUBE_FACES, face_axes
from .interior import HUB, build_interior
from .visuals import (ASSET_DIR, CAP_RGBA, CLAMP, DRIVE_PARTS, GEARBOX_RGBA, TYRE_RGBA,
                      build_tyre)
from .materials import WheelConfig
from .skin import SkinModel, quat_from_mat
from .textures import BLOCK_HEIGHT


def _f(v, p=6):
    v = np.atleast_1d(np.asarray(v, float))
    return " ".join(f"{x:.{p}g}" for x in v)


# Module orientations in their parent frame: columns are the module x, y, z axes.
ORIENT_LEFT = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)    # axle along +Y
ORIENT_RIGHT = np.array([[-1, 0, 0], [0, 0, -1], [0, -1, 0]], float)  # axle along -Y
# columns: LEFT x(1,0,0) y(0,0,-1) z(0,1,0); RIGHT x(-1,0,0) y(0,0,-1) z(0,-1,0)


def lookat_xyaxes(eye, target=(0, 0, 0)):
    d = np.asarray(target, float) - np.asarray(eye, float)
    d /= np.linalg.norm(d)
    right = np.cross(d, [0, 0, 1.0]); right /= np.linalg.norm(right)
    up = np.cross(right, d)
    return f"{_f(right, 4)} {_f(up, 4)}"


@dataclass
class ModuleSpec:
    prefix: str
    pos: tuple
    orient: np.ndarray
    forward_sign: float = 1.0   # +1 if positive wheel speed drives the robot forward (+x)


@dataclass
class ModuleXML:
    body: str
    tendons: str
    actuators: str
    sensors: str
    deformable: str


def module_xml(spec: ModuleSpec, cfg: WheelConfig, skin: SkinModel, gravcomp=False) -> ModuleXML:
    g = cfg.geometry
    p = spec.prefix
    gc = ' gravcomp="1"' if gravcomp else ""
    N = skin.n
    q = quat_from_mat(spec.orient)
    go = g.gearbox_offset
    L = []
    a = L.append
    a(f'<body name="{p}drive" pos="{_f(spec.pos)}" quat="{_f(q)}"{gc}>')
    a(f'  <inertial pos="0 0 {-(go + 0.03):.5f}" mass="{cfg.drive_mass}" '
      f'diaginertia="6e-4 6e-4 3e-4"/>')
    a(f'  <geom name="{p}gearbox" class="robot" type="cylinder" size="0.035 0.03" '
      f'pos="0 0 {-(go + 0.03):.5f}" mass="0" group="3"/>')
    # --- looks (group 2): gearbox, motor gears, still drive parts from stl/, camera
    a(f'  <geom class="vis" type="cylinder" size="0.035 0.03" pos="0 0 {-(go + 0.03):.5f}" rgba="{_f(GEARBOX_RGBA)}"/>')
    for ang in (135, 315):
        c = 0.021 * np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
        a(f'  <geom class="vis" type="cylinder" size="0.011 0.005" pos="{c[0]:.5f} {c[1]:.5f} {-go + 0.007:.5f}" rgba="0.3 0.3 0.3 1"/>')
    for name, turns, z, q, rgba in DRIVE_PARTS:
        if not turns:
            a(f'  <geom class="vis" type="mesh" mesh="vis_{name}" pos="0 0 {z * 1e-3 - go:.5f}" quat="{_f(q)}" rgba="{_f(rgba)}"/>')
    a(f'  <geom class="vis" type="cylinder" size="0.019 {(go - 0.043 - 0.0256) / 2:.5f}" '
      f'pos="0 0 {(-go + 0.043 - 0.0256) / 2:.5f}" rgba="1 0.84 0 1"/>')
    a('  <geom class="vis" type="box" size="0.016 0.016 0.0008" pos="0 0 -0.0208" rgba="0.2 0.55 0.35 1"/>')
    a('  <geom class="vis" type="cylinder" size="0.008 0.01" pos="0 0 -0.01" rgba="0.15 0.15 0.15 1"/>')
    a(f'  <site name="{p}cam" pos="0 0 0" size="0.003" group="5"/>')
    for name, (look, up) in CUBE_FACES.items():
        right, up_ = face_axes(look, up)
        a(f'  <camera name="{p}cam_{name}" pos="0 0 0" xyaxes="{_f(right)} {_f(up_)}" fovy="90"/>')
    a(f'  <camera name="{p}cam_preview" pos="0 0 0" xyaxes="1 0 0 0 -1 0" fovy="150"/>')
    # ---- turning hub ---------------------------------------------------------
    a(f'  <body name="{p}hub"{gc}>')
    a(f'    <joint name="{p}wheel" type="hinge" axis="0 0 1" damping="0.002" armature="5e-4"/>')
    a(f'    <inertial pos="0 0 {-g.cut_d + 0.01:.5f}" mass="{cfg.hub_mass}" '
      f'diaginertia="2e-4 2e-4 3e-4"/>')
    a(f'    <geom name="{p}cup" class="robot" type="cylinder" size="{g.cup_r:.5f} 0.004" '
      f'pos="0 0 {-g.cut_d - 0.004:.5f}" mass="0" group="3"/>')
    for name, turns, z, q, rgba in DRIVE_PARTS + ([] if g.flex_pockets else [CLAMP]):
        if not turns:
            continue
        reps = 3 if name == "clamp" else 1
        for k in range(reps):
            qq = q if reps == 1 else (math.cos(k * math.pi / 3), 0, 0, math.sin(k * math.pi / 3))
            a(f'    <geom class="vis" type="mesh" mesh="vis_{name}" pos="0 0 {z * 1e-3 - go:.5f}" quat="{_f(qq)}" rgba="{_f(rgba)}"/>')
    if g.front_d is not None:
        ro = math.sqrt(g.ball_r ** 2 - g.front_d ** 2)
        a(f'    <geom class="vis" type="cylinder" size="{ro - 0.0005:.5f} 0.001" pos="0 0 {g.front_d + 0.001:.5f}" rgba="{_f(CAP_RGBA)}"/>')
    for k, c in enumerate(skin.anchor_pads):
        a(f'    <geom name="{p}ap{k}" class="pad" size="{skin.anchor_pad_radius:.5f}" pos="{_f(c)}" mass="0"/>')
    for k, c in enumerate(skin.anchor_positions()):
        a(f'    <site name="{p}a{k}" pos="{_f(c)}" size="0.0005" group="5"/>')
    # ---- skin nodes ------------------------------------------------------------
    ka_tot = skin.ka.copy()
    np.add.at(ka_tot, skin.anchor_edges[:, 0], skin.kc_anchor)
    P = skin.node_positions()
    for i in range(N):
        sp = skin.spacing[i]
        R = skin.frames[i]
        a(f'    <body name="{p}n{i}" pos="{_f(P[i])}" quat="{_f(quat_from_mat(R))}"{gc}>')
        rng_t = 0.4 * sp
        for ax, axis, k, c in (("x", "1 0 0", skin.kt[i], skin.damping[i, 0]),
                               ("y", "0 1 0", skin.kt[i], skin.damping[i, 1]),
                               ("z", "0 0 1", ka_tot[i], skin.damping[i, 2])):
            rng = f"-{rng_t:.5f} {rng_t:.5f}" if ax != "z" else f"{-0.35 * g.ball_r:.5f} 0.004"
            a(f'      <joint name="{p}n{i}{ax}" type="slide" axis="{axis}" stiffness="{k:.6g}" '
              f'damping="{c:.6g}" armature="{skin.armature[i]:.6g}" range="{rng}"/>')
        a(f'      <inertial pos="0 0 0" mass="{skin.mass[i]:.6g}" diaginertia="1e-9 1e-9 1e-9"/>')
        pads = skin.pads[i]
        for c in pads:
            a(f'      <geom class="pad" size="{skin.pad_radius[i]:.5f}" pos="{_f(c)}" mass="0"/>')
        a(f'      <site name="{p}m{i}" class="marker" pos="{_f(skin.marker_local[i])}"/>')
        a(f'      <site name="{p}s{i}" pos="0 0 0" size="0.0003" group="5"/>')
        zc = float(pads[:, 2].mean())
        rt = float(np.linalg.norm(pads[:, :2], axis=1).max()) + 1.3 * skin.pad_radius[i]
        a(f'      <site name="{p}t{i}" type="sphere" pos="0 0 {zc:.5f}" size="{rt:.5f}" group="5"/>')
        a('    </body>')
    a('  </body>')
    a('</body>')
    body = "\n".join(L)

    T = []
    for e, ((i, j), kc) in enumerate(zip(skin.edges, skin.kc)):
        T.append(f'<fixed name="{p}c{e}" stiffness="{kc:.6g}"><joint joint="{p}n{i}z" coef="1"/>'
                 f'<joint joint="{p}n{j}z" coef="-1"/></fixed>')
    for e, ((i, j), k) in enumerate(zip(skin.edges, skin.kmem)):
        T.append(f'<spatial name="{p}e{e}" stiffness="{k:.6g}" group="5" width="0.0003">'
                 f'<site site="{p}s{i}"/><site site="{p}s{j}"/></spatial>')
    for e, ((i, an), k) in enumerate(zip(skin.anchor_edges, skin.kmem_anchor)):
        T.append(f'<spatial name="{p}ea{e}" stiffness="{k:.6g}" group="5" width="0.0003">'
                 f'<site site="{p}s{i}"/><site site="{p}a{an}"/></spatial>')
    tendons = "\n".join(T)

    act = (f'<velocity name="{p}motor" joint="{p}wheel" kv="{cfg.motor_kv}" '
           f'ctrlrange="{-cfg.max_wheel_speed} {cfg.max_wheel_speed}" '
           f'forcerange="{-cfg.motor_torque} {cfg.motor_torque}"/>')

    S = [f'<jointpos name="{p}wheel_pos" joint="{p}wheel"/>',
         f'<jointvel name="{p}wheel_vel" joint="{p}wheel"/>',
         f'<actuatorfrc name="{p}motor_frc" actuator="{p}motor"/>']
    S += [f'<touch name="{p}touch{i}" site="{p}t{i}"/>' for i in range(N)]
    sensors = "\n".join(S)

    deformable = interior_skins_xml(p, cfg, skin)
    return ModuleXML(body, tendons, act, sensors, deformable)


def _skin_xml(name, material, verts, bones_arr, weights_arr, faces, p, skin, group=0):
    """One MuJoCo <skin>: vertices and bind poses in the hub frame, linear-blend
    weights to the node bodies (or the hub)."""
    if not len(faces):
        return ""
    P0 = skin.node_positions()
    used = np.unique(faces)
    remap = -np.ones(len(verts), int)
    remap[used] = np.arange(len(used))
    V, F = verts[used], remap[faces]
    bones: dict = {}
    for local, v in enumerate(used):
        for b, w in zip(bones_arr[v], weights_arr[v]):
            if b >= -1 and w > 0:
                ids, ws = bones.setdefault(int(b), ([], []))
                ids.append(local); ws.append(w)
    D = [f'<skin name="{p}skin_{name}" material="{material}" group="{group}" '
         f'vertex="{_f(V.ravel(), 7)}" face="{" ".join(map(str, F.ravel()))}">']
    for b in sorted(bones):
        ids, ws = bones[b]
        if b == HUB:
            body, bp, bq = f"{p}hub", np.zeros(3), np.array([1.0, 0, 0, 0])
        else:
            body, bp, bq = f"{p}n{b}", P0[b], quat_from_mat(skin.frames[b])
        D.append(f'  <bone body="{body}" bindpos="{_f(bp, 8)}" bindquat="{_f(bq, 8)}" '
                 f'vertid="{" ".join(map(str, ids))}" vertweight="{_f(ws, 5)}"/>')
    D.append("</skin>")
    return "\n".join(D)


def interior_skins_xml(p: str, cfg: WheelConfig, skin: SkinModel) -> str:
    """Skins for the inside of the ball (ribs + wall, pockets, caps) and, if
    cfg.visual_tyre, the outer tread tyre. All deform with the skin nodes."""
    mesh = build_interior(cfg.geometry, skin)
    out = [_skin_xml(part, f"interior_{part}", mesh.verts, mesh.bones, mesh.weights, F, p, skin)
           for part, F in (("inner", mesh.surface), ("pocket", mesh.pockets), ("cap", mesh.caps))]
    if cfg.visual_tyre:
        t = build_tyre(cfg.geometry, skin, n_az=cfg.tyre_az)
        out.append(_skin_xml("tyre", "tyre", t.verts, t.bones, t.weights, t.faces, p, skin))
    return "\n".join(o for o in out if o)


def _mesh_assets():
    names = [n for n, *_ in DRIVE_PARTS] + [CLAMP[0]]
    return "\n".join(f'    <mesh name="vis_{n}" file="{os.path.join(ASSET_DIR, n + ".stl")}" scale="0.001 0.001 0.001"/>'
                     for n in names)


def _header(name, cfg: WheelConfig, memory="512M"):
    tc = 2 * cfg.timestep
    return f"""<mujoco model="{name}">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{cfg.timestep}" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <size memory="{memory}"/>
  <visual>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.6 0.6 0.6" specular="0.1 0.1 0.1"/>
    <map znear="0.002" zfar="40"/>
    <quality shadowsize="4096"/>
    <global offwidth="1280" offheight="960"/>
  </visual>
  <default>
    <geom solref="{tc:.6g} 1" solimp="0.95 0.99 0.001 0.5 2"/>
    <default class="env"><geom contype="1" conaffinity="2" condim="3"/></default>
    <default class="robot"><geom contype="2" conaffinity="1" condim="3" friction="0.01 0.005 0.0001"/></default>
    <default class="pad"><geom type="sphere" contype="2" conaffinity="1" condim="3"
        friction="0.01 0.005 0.0001" rgba="0.12 0.12 0.12 1" group="3"/></default>
    <default class="vis"><geom contype="0" conaffinity="0" group="2" mass="0"/></default>
    <default class="hidden"><geom contype="0" conaffinity="0" group="3" rgba="0.6 0.6 0.6 1"/></default>
    <default class="marker"><site type="sphere" size="0.00125" material="marker" group="0"/></default>
  </default>
  <asset>
    <material name="marker" rgba="{_f(cfg.marker_rgba)}" emission="1"/>
    <material name="interior_inner" rgba="{_f(cfg.inner_rgba)}" specular="0.3" shininess="0.3"/>
    <material name="interior_pocket" rgba="{_f(cfg.pocket_rgba)}" specular="0.2" shininess="0.2"/>
    <material name="interior_cap" rgba="{_f(cfg.cap_rgba)}" specular="0.1"/>
    <material name="tyre" rgba="{_f(TYRE_RGBA)}" specular="0.25" shininess="0.3"/>
{_mesh_assets()}
    <texture name="grid" type="2d" builtin="checker" rgb1="0.22 0.3 0.38" rgb2="0.16 0.22 0.3"
             width="512" height="512" mark="edge" markrgb="0.3 0.4 0.5"/>
    <material name="grid" texture="grid" texrepeat="10 10" reflectance="0.05"/>
    <material name="printed" rgba="0.85 0.55 0.22 1"/>
    <material name="ground" rgba="0.45 0.42 0.38 1"/>
"""


@dataclass
class SceneXML:
    xml: str
    modules: list            # ModuleSpec list
    hfields: dict = field(default_factory=dict)   # name -> dict(nrow, ncol, size)
    meta: dict = field(default_factory=dict)


def rig_xml(cfg: WheelConfig, skin: SkinModel, bed_size=(0.15, 0.06), bed_res=5e-4,
            clearance=0.003, memory="512M") -> SceneXML:
    """X/Z gantry rig (like your Arduino X/Z texture rig) holding one wheel module
    over a 3D-printed texture bed. Axle along +Y, so rolling moves along X."""
    g = cfg.geometry
    nx = int(round(bed_size[0] / bed_res)) + 1
    ny = int(round(bed_size[1] / bed_res)) + 1
    z0 = BLOCK_HEIGHT + g.ball_r + clearance
    spec = ModuleSpec("w0_", (0, 0, 0), ORIENT_LEFT, forward_sign=1.0)
    m = module_xml(spec, cfg, skin, gravcomp=True)
    kp, mg = 2e5, 3.0
    damp = 2 * math.sqrt(kp * mg)
    xml = _header("tactile_wheel_rig", cfg, memory) + f"""    <hfield name="bed" nrow="{ny}" ncol="{nx}" size="{bed_size[0] / 2} {bed_size[1] / 2} {BLOCK_HEIGHT} 0.002"/>
  </asset>
  <worldbody>
    <light pos="0.3 -0.4 0.8" dir="-0.3 0.4 -0.8" diffuse="0.7 0.7 0.7" castshadow="false"/>
    <geom name="table" class="env" type="plane" size="0.4 0.4 0.01" material="grid"/>
    <geom name="bed" class="env" type="hfield" hfield="bed" pos="0 0 0" material="printed"/>
    <body name="gantry_x" pos="0 0 {z0:.5f}" gravcomp="1">
      <joint name="rig_x" type="slide" axis="1 0 0" damping="{damp:.5g}" range="-0.08 0.08"/>
      <inertial pos="0 0 0" mass="2" diaginertia="0.01 0.01 0.01"/>
      <body name="gantry_z" gravcomp="1">
        <joint name="rig_z" type="slide" axis="0 0 1" damping="{damp:.5g}" range="-0.04 0.06"/>
        <inertial pos="0 0 0" mass="1" diaginertia="0.005 0.005 0.005"/>
        <geom class="hidden" type="box" size="0.02 0.01 0.06" pos="0 -0.16 0.04" mass="0"/>
{_indent(m.body, 8)}
      </body>
    </body>
  </worldbody>
  <tendon>
{_indent(m.tendons, 4)}
  </tendon>
  <deformable>
{_indent(m.deformable, 4)}
  </deformable>
  <actuator>
    <position name="rig_x" joint="rig_x" kp="{kp:.6g}" ctrlrange="-0.08 0.08"/>
    <position name="rig_z" joint="rig_z" kp="{kp:.6g}" ctrlrange="-0.04 0.06"/>
    {m.actuators}
  </actuator>
  <sensor>
    <actuatorfrc name="rig_x_frc" actuator="rig_x"/>
    <actuatorfrc name="rig_z_frc" actuator="rig_z"/>
    <jointpos name="rig_x_pos" joint="rig_x"/>
    <jointpos name="rig_z_pos" joint="rig_z"/>
{_indent(m.sensors, 4)}
  </sensor>
</mujoco>
"""
    return SceneXML(xml, [spec], {"bed": dict(nrow=ny, ncol=nx, size=(bed_size[0] / 2, bed_size[1] / 2, BLOCK_HEIGHT, 0.002))},
                    dict(z0=z0, clearance=clearance, bed_size=bed_size, bed_res=bed_res))


def rover_xml(cfg: WheelConfig, skin: SkinModel, terrain_size=(3.0, 3.0), terrain_res=0.005,
              zrange=0.3, layout="diff", chassis_mass=2.0, half_track=0.19,
              memory="1G") -> SceneXML:
    """Rover with tactile ball wheels whose cameras never turn.

    layout="diff": two driven tactile wheels + a rear caster ball (differential drive);
    layout="skid4": four driven tactile wheels (skid steer).
    The real robot's layout isn't in the repo, so these are parametric guesses.
    """
    g = cfg.geometry
    nx = int(round(terrain_size[0] / terrain_res)) + 1
    ny = int(round(terrain_size[1] / terrain_res)) + 1
    if layout == "diff":
        specs = [ModuleSpec("wl_", (0.05, half_track, 0), ORIENT_LEFT, +1.0),
                 ModuleSpec("wr_", (0.05, -half_track, 0), ORIENT_RIGHT, -1.0)]
    elif layout == "skid4":
        specs = [ModuleSpec("wfl_", (0.14, half_track, 0), ORIENT_LEFT, +1.0),
                 ModuleSpec("wfr_", (0.14, -half_track, 0), ORIENT_RIGHT, -1.0),
                 ModuleSpec("wbl_", (-0.14, half_track, 0), ORIENT_LEFT, +1.0),
                 ModuleSpec("wbr_", (-0.14, -half_track, 0), ORIENT_RIGHT, -1.0)]
    else:
        raise ValueError("layout must be 'diff' or 'skid4'")
    mods = [module_xml(s, cfg, skin) for s in specs]
    caster = ""
    if layout == "diff":
        cr = 0.025
        caster = f"""      <body name="caster" pos="-0.17 0 {-(g.ball_r - cr):.5f}">
        <joint name="caster" type="ball" damping="1e-4"/>
        <geom name="caster" class="robot" type="sphere" size="{cr}" mass="0.05" rgba="0.7 0.7 0.7 1"/>
      </body>"""
    hl = max(s.pos[0] for s in specs) + 0.06
    xml = _header("tactile_wheel_rover", cfg, memory) + f"""    <hfield name="terrain" nrow="{ny}" ncol="{nx}" size="{terrain_size[0] / 2} {terrain_size[1] / 2} {zrange} 0.05"/>
  </asset>
  <worldbody>
    <light directional="true" pos="0 0 3" dir="0.3 0.2 -1" diffuse="0.7 0.7 0.7" castshadow="false"/>
    <geom name="terrain" class="env" type="hfield" hfield="terrain" pos="0 0 0" material="ground"/>
    <geom name="floor" class="env" type="plane" pos="0 0 -0.0005" size="20 20 0.1" material="grid"/>
    <body name="chassis" pos="0 0 {g.ball_r + 0.01:.4f}">
      <freejoint name="root"/>
      <inertial pos="0 0 0.01" mass="{chassis_mass}" diaginertia="0.02 0.03 0.04"/>
      <geom name="chassis" class="robot" type="box" size="{hl:.3f} 0.08 0.03" pos="0 0 0.01" rgba="0.75 0.4 0.15 1" mass="0"/>
      <site name="imu" pos="0 0 0.01" size="0.005"/>
      <camera name="chase" pos="-0.7 -0.5 0.45" xyaxes="{lookat_xyaxes((-0.7, -0.5, 0.45))}" mode="trackcom"/>
{chr(10).join(_indent(m.body, 6) for m in mods)}
{caster}
    </body>
  </worldbody>
  <tendon>
{chr(10).join(_indent(m.tendons, 4) for m in mods)}
  </tendon>
  <deformable>
{chr(10).join(_indent(m.deformable, 4) for m in mods)}
  </deformable>
  <actuator>
{chr(10).join(_indent(m.actuators, 4) for m in mods)}
  </actuator>
  <sensor>
    <framepos name="base_pos" objtype="site" objname="imu"/>
    <framequat name="base_quat" objtype="site" objname="imu"/>
    <velocimeter name="base_vel" site="imu"/>
    <gyro name="base_gyro" site="imu"/>
    <accelerometer name="base_acc" site="imu"/>
{chr(10).join(_indent(m.sensors, 4) for m in mods)}
  </sensor>
</mujoco>
"""
    return SceneXML(xml, specs, {"terrain": dict(nrow=ny, ncol=nx, size=(terrain_size[0] / 2, terrain_size[1] / 2, zrange, 0.05))},
                    dict(terrain_size=terrain_size, terrain_res=terrain_res, zrange=zrange, layout=layout))


def _indent(s, n):
    pad = " " * n
    return "\n".join(pad + line for line in s.splitlines())
