"""Compiled scenes: the X/Z texture rig and the rover on terrain."""
from __future__ import annotations

import functools

import numpy as np

from .builder import rig_xml, rover_xml
from .materials import WheelConfig
from .sensor import TactileWheelSensor
from .skin import build_skin
from .terrains import Terrain, make_terrain
from .textures import BLOCK_HEIGHT, heightmap_from_stl, texture_heightmap


@functools.lru_cache(maxsize=8)
def _cached_skin(cfg: WheelConfig):
    return build_skin(cfg)


class _Scene:
    def __init__(self, cfg: WheelConfig, sx):
        import mujoco
        self.mj = mujoco
        self.cfg = cfg
        self.skin = _cached_skin(cfg)
        self.spec = sx
        self.xml = sx.xml
        self.model = mujoco.MjModel.from_xml_string(sx.xml)
        self.data = mujoco.MjData(self.model)
        self.sensors = [TactileWheelSensor(self.model, self.data, s.prefix, self.skin, cfg,
                                           s.forward_sign) for s in sx.modules]
        self._renderers = []
        self._viewer = None

    # --- heightfields -------------------------------------------------------------
    def _hid(self, name):
        return self.mj.mj_name2id(self.model, self.mj.mjtObj.mjOBJ_HFIELD, name)

    def set_hfield(self, name: str, heights: np.ndarray):
        """Write a heightmap (metres above the hfield geom's origin, row = y) into a
        compiled hfield. Shape must match the hfield's nrow x ncol."""
        hid = self._hid(name)
        nrow, ncol = self.model.hfield_nrow[hid], self.model.hfield_ncol[hid]
        if heights.shape != (nrow, ncol):
            raise ValueError(f"heightmap {heights.shape} != hfield {(nrow, ncol)}")
        zr = self.model.hfield_size[hid, 2]
        adr = self.model.hfield_adr[hid]
        self.model.hfield_data[adr:adr + nrow * ncol] = np.clip(heights / zr, 0, 1).ravel()
        for r in self._renderers:
            ctx = getattr(r, "_mjr_context", None)
            if ctx is not None:
                self.mj.mjr_uploadHField(self.model, ctx, hid)
        if self._viewer is not None:
            self._viewer.update_hfield(hid)

    def renderer(self, height=None, width=None):
        """A mujoco.Renderer sized for the fisheye cube faces (kept so hfield edits
        get uploaded to it)."""
        n = height or self.cfg.camera_face_px
        r = self.mj.Renderer(self.model, n, width or n)
        self._renderers.append(r)
        return r

    def launch_viewer(self):
        import mujoco.viewer
        self._viewer = mujoco.viewer.launch_passive(self.model, self.data)
        return self._viewer

    def step(self, n=1):
        self.mj.mj_step(self.model, self.data, nstep=n)

    def forward(self):
        self.mj.mj_forward(self.model, self.data)

    def _id(self, t, name):
        return self.mj.mj_name2id(self.model, t, name)


class RigScene(_Scene):
    """X/Z rig with one wheel over a texture bed.

    Controls: ``set_xz(x, z)`` gantry targets (m), ``press(depth)`` lowers the ball
    ``depth`` metres past first contact with the texture's highest point,
    ``sensor.set_wheel_speed(rad/s)`` or ``sensor.set_passive()``.
    """

    def __init__(self, cfg: WheelConfig | None = None, texture=0, bed_size=(0.15, 0.06),
                 bed_res=5e-4, **kw):
        cfg = cfg or WheelConfig()
        sx = rig_xml(cfg, _cached_skin(cfg), bed_size=bed_size, bed_res=bed_res, **kw)
        super().__init__(cfg, sx)
        self.sensor = self.sensors[0]
        A = self.mj.mjtObj.mjOBJ_ACTUATOR
        self.act_x, self.act_z = self._id(A, "rig_x"), self._id(A, "rig_z")
        J = self.mj.mjtObj.mjOBJ_JOINT
        self.jx = self.model.jnt_qposadr[self._id(J, "rig_x")]
        self.jz = self.model.jnt_qposadr[self._id(J, "rig_z")]
        SE = self.mj.mjtObj.mjOBJ_SENSOR
        self.zfrc_adr = self.model.sensor_adr[self._id(SE, "rig_z_frc")]
        self.xfrc_adr = self.model.sensor_adr[self._id(SE, "rig_x_frc")]
        self.bed_geom = self._id(self.mj.mjtObj.mjOBJ_GEOM, "bed")
        self.texture_id = None
        self.set_texture(texture)
        self.set_friction(1.0)

    @property
    def clearance(self):
        return self.spec.meta["clearance"]

    def set_texture(self, texture, offset=(0.0, 0.0), rotation=0.0, scale=1.0):
        """texture: int id (0-19, same numbering as 3D-textures objects/z{i}_surface.stl),
        a path to an STL, or a heightmap array matching the bed."""
        nrow, ncol = self.spec.hfields["bed"]["nrow"], self.spec.hfields["bed"]["ncol"]
        bs, res = self.spec.meta["bed_size"], self.spec.meta["bed_res"]
        if isinstance(texture, (int, np.integer)):
            H, _, _ = texture_heightmap(int(texture), bs, res, offset, rotation, scale)
        elif isinstance(texture, str) and texture == "flat":
            H = np.full((nrow, ncol), BLOCK_HEIGHT)
        elif isinstance(texture, str):
            Hs, _, _ = heightmap_from_stl(texture, res)
            H = np.full((nrow, ncol), BLOCK_HEIGHT - 0.004)
            h, w = min(nrow, Hs.shape[0]), min(ncol, Hs.shape[1])
            r0, c0 = (nrow - h) // 2, (ncol - w) // 2
            H[r0:r0 + h, c0:c0 + w] = Hs[:h, :w]
        else:
            H = np.asarray(texture, float)
        self.set_hfield("bed", H)
        self.texture_id = texture if isinstance(texture, (int, np.integer)) else None

    def set_friction(self, multiplier: float = 1.0):
        """Ball/texture friction = material friction x multiplier."""
        mu = self.cfg.material.friction * multiplier
        self.model.geom_friction[self.bed_geom] = [mu, 0.005, 1e-4]
        tid = self._id(self.mj.mjtObj.mjOBJ_GEOM, "table")
        self.model.geom_friction[tid] = [mu, 0.005, 1e-4]

    def set_xz(self, x: float, z: float):
        self.data.ctrl[self.act_x] = x
        self.data.ctrl[self.act_z] = z

    def z_for_depth(self, depth: float) -> float:
        """rig_z target that pushes the undeformed ball ``depth`` m into the bed top."""
        return -(self.clearance + depth)

    def press(self, depth: float, x: float | None = None):
        self.set_xz(self.data.qpos[self.jx] if x is None else x, self.z_for_depth(depth))

    def normal_force(self) -> float:
        """Load on the Z axis (N), positive when pressing down; like a load cell."""
        return float(-self.data.sensordata[self.zfrc_adr])

    def drag_force(self) -> float:
        """Force the X axis applies to move the ball along +x (N)."""
        return float(self.data.sensordata[self.xfrc_adr])

    def gantry(self):
        return float(self.data.qpos[self.jx]), float(self.data.qpos[self.jz])

    def reset(self):
        self.mj.mj_resetData(self.model, self.data)
        self.forward()


class RoverScene(_Scene):
    """Rover with tactile ball wheels on a heightfield terrain."""

    def __init__(self, cfg: WheelConfig | None = None, terrain="flat", terrain_size=(3.0, 3.0),
                 terrain_res=0.005, layout="diff", seed=None, **kw):
        cfg = cfg or WheelConfig(pad_spheres=1)
        sx = rover_xml(cfg, _cached_skin(cfg), terrain_size=terrain_size,
                       terrain_res=terrain_res, layout=layout, **kw)
        super().__init__(cfg, sx)
        self.terrain_geom = self._id(self.mj.mjtObj.mjOBJ_GEOM, "terrain")
        self.default_solref = self.model.geom_solref[self.terrain_geom].copy()
        J = self.mj.mjtObj.mjOBJ_JOINT
        self.root_q = self.model.jnt_qposadr[self._id(J, "root")]
        self.root_v = self.model.jnt_dofadr[self._id(J, "root")]
        self.terrain: Terrain | None = None
        self.set_terrain(terrain, seed=seed)

    def set_terrain(self, terrain, seed=None, **kw):
        """terrain: a name from terrains.TERRAIN_NAMES, "mixed", or a Terrain."""
        if isinstance(terrain, str):
            terrain = make_terrain(terrain, self.spec.meta["terrain_size"],
                                   self.spec.meta["terrain_res"], seed=seed, **kw)
        H = terrain.heights - terrain.heights.min()
        if H.max() > self.spec.meta["zrange"]:
            raise ValueError("terrain taller than the hfield's zrange")
        terrain.heights = H
        self.set_hfield("terrain", H)
        mu = self.cfg.material.friction * terrain.friction
        self.model.geom_friction[self.terrain_geom] = [mu, 0.005, 1e-4]
        tc = terrain.solref[0]
        self.model.geom_solref[self.terrain_geom] = self.default_solref if tc <= 0 else [tc, terrain.solref[1]]
        self.terrain = terrain

    def reset(self, x=None, y=0.0, yaw=0.0):
        """Place the rover (default: 0.4 m in from the -x edge) resting on the terrain."""
        self.mj.mj_resetData(self.model, self.data)
        sx = self.spec.meta["terrain_size"][0]
        x = -sx / 2 + 0.4 if x is None else x
        z = float(self.terrain.height_at(x, y)) + self.cfg.geometry.ball_r + 0.01
        q = self.data.qpos
        q[self.root_q:self.root_q + 3] = [x, y, z]
        q[self.root_q + 3:self.root_q + 7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        self.forward()

    def drive(self, v_left: float, v_right: float):
        """Wheel speeds (rad/s, + = forward) for the left and right side."""
        for s in self.sensors:
            s.set_wheel_speed(v_left if s.p.startswith(("wl", "wfl", "wbl")) else v_right)

    def base_pose(self):
        q = self.data.qpos[self.root_q:self.root_q + 7]
        return q[:3].copy(), q[3:].copy()

    def base_velocity(self):
        return self.data.qvel[self.root_v:self.root_v + 6].copy()
