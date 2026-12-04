"""Gymnasium environments for tactile wheel tasks.

TactileWheelRigEnv   one wheel on the X/Z rig over the 3D-printed textures
  task="press"     reach and hold a target normal force
  task="roll"      roll across the texture at a target force without slipping
  task="explore"   no reward; labels in `info` (texture id, force, slip) for
                   classification / representation learning
  tactile_image=True adds OpenGL fisheye renders, "software" adds the OpenCV render
  of the ball's inside (pockets, ribs, markers) that needs no OpenGL

TactileRoverEnv      rover with tactile ball wheels on terrain
  task="traverse"          drive forward (+x) without slipping or tipping
  task="terrain_classify"  `mixed` terrain strips; `info["terrain_label"]` is the
                           ground truth under the robot at every step

Gymnasium is optional: without it the envs still work (reset/step with the same
return values) but have no `observation_space` / `action_space`.
"""
from __future__ import annotations

import numpy as np

from .materials import WheelConfig
from .scenes import RigScene, RoverScene
from .terrains import TERRAIN_NAMES
from .textures import N_TEXTURES, TEXTURE_NAMES

try:
    import gymnasium as gym
    from gymnasium import spaces
    _Base = gym.Env
except ImportError:          # pragma: no cover
    gym, spaces = None, None

    class _Base:             # minimal stand-in
        metadata: dict = {}

        def reset(self, seed=None, options=None):
            if seed is not None:
                self.np_random = np.random.default_rng(seed)


def _tactile_space(n, size):
    return spaces.Dict({
        "markers_2d": spaces.Box(-np.inf, np.inf, (n, 2), np.float32),
        "node_disp": spaces.Box(-np.inf, np.inf, (n, 3), np.float32),
        "touch": spaces.Box(0, np.inf, (n,), np.float32),
    })


def _tactile_obs(sensor, size):
    uv = sensor.markers_2d(size)
    return {"markers_2d": np.nan_to_num(uv / size, nan=-1.0).astype(np.float32),
            "node_disp": sensor.node_displacement().astype(np.float32),
            "touch": sensor.touch().astype(np.float32)}


class TactileWheelRigEnv(_Base):
    metadata = {"render_modes": ["rgb_array"]}

    def __init__(self, task="roll", material="tpu_95a", geometry="tpu", textures=None,
                 control_hz=50, episode_seconds=4.0, image_size=240, tactile_image=False,
                 randomize=True, target_force=(2.0, 10.0), cfg: WheelConfig | None = None,
                 seed=None, **scene_kw):
        assert task in ("press", "roll", "explore")
        self.task = task
        self.cfg = cfg or WheelConfig.make(material, geometry)
        self.scene = RigScene(self.cfg, **scene_kw)
        self.textures = list(range(N_TEXTURES)) if textures is None else list(textures)
        self.n_sub = max(1, round(1 / (control_hz * self.cfg.timestep)))
        self.ctrl_dt = self.n_sub * self.cfg.timestep
        self.max_steps = int(episode_seconds / self.ctrl_dt)
        self.image_size, self.tactile_image = image_size, tactile_image
        self.randomize, self.force_range = randomize, target_force
        self.np_random = np.random.default_rng(seed)
        self._renderer = None
        n = self.scene.skin.n
        if spaces is not None:
            d = {"tactile": _tactile_space(n, image_size),
                 "proprio": spaces.Box(-np.inf, np.inf, (6,), np.float32)}
            if tactile_image:
                d["image"] = spaces.Box(0, 255, (image_size, image_size, 3), np.uint8)
            self.observation_space = spaces.Dict(d)
            # [x speed, z speed, wheel speed], each in [-1, 1]
            self.action_space = spaces.Box(-1.0, 1.0, (3,), np.float32)
        self.vx_max, self.vz_max = 0.03, 0.01

    # ------------------------------------------------------------------------
    def _obs(self):
        s, sc = self.scene.sensor, self.scene
        x, z = sc.gantry()
        o = {"tactile": _tactile_obs(s, self.image_size),
             "proprio": np.array([x, z, s.wheel_speed() * s.forward_sign, s.motor_torque(),
                                  sc.normal_force(), sc.drag_force()], np.float32)}
        if self.tactile_image == "software":
            o["image"] = s.interior_image(self.image_size)
        elif self.tactile_image:
            if self._renderer is None:
                self._renderer = sc.renderer()
            o["image"] = s.render_fisheye(self._renderer, self.image_size)
        return o

    def _slip(self):
        s = self.scene.sensor
        v = self.scene.data.qvel[self.scene.model.jnt_dofadr[
            self.scene.mj.mj_name2id(self.scene.model, self.scene.mj.mjtObj.mjOBJ_JOINT, "rig_x")]]
        vw = s.wheel_speed() * s.forward_sign * self.cfg.geometry.ball_r
        return float(vw - v), float(v)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.np_random = np.random.default_rng(seed)
        options = options or {}
        rng = self.np_random
        tid = int(options.get("texture", rng.choice(self.textures)))
        off = rng.uniform(-np.pi, np.pi, 2) * 1e-3 if self.randomize else (0.0, 0.0)
        rot = rng.uniform(-0.05, 0.05) if self.randomize else 0.0
        self.scene.reset()
        self.scene.set_texture(tid, offset=off, rotation=rot)
        self.scene.set_friction(rng.uniform(0.85, 1.15) if self.randomize else 1.0)
        self.target_force = float(options.get("target_force", rng.uniform(*self.force_range)))
        self.x_t, self.z_t = -0.04, 0.0
        self.scene.set_xz(self.x_t, self.z_t)
        self.scene.data.qpos[self.scene.jx] = self.x_t
        self.scene.forward()
        self.t = 0
        self.texture = tid
        return self._obs(), self._info()

    def _info(self):
        slip, v = self._slip()
        return {"texture_id": self.texture, "texture_name": TEXTURE_NAMES[self.texture],
                "normal_force": self.scene.normal_force(), "target_force": self.target_force,
                "slip_velocity": slip, "x_velocity": v, "material": self.cfg.material.name}

    def step(self, action):
        a = np.clip(np.asarray(action, float), -1, 1)
        self.x_t = float(np.clip(self.x_t + a[0] * self.vx_max * self.ctrl_dt, -0.06, 0.06))
        self.z_t = float(np.clip(self.z_t + a[1] * self.vz_max * self.ctrl_dt, -0.03, 0.02))
        self.scene.set_xz(self.x_t, self.z_t)
        self.scene.sensor.set_wheel_speed(a[2] * self.cfg.max_wheel_speed)
        x0 = self.scene.gantry()[0]
        self.scene.step(self.n_sub)
        self.t += 1
        obs, info = self._obs(), self._info()
        F, Ft = info["normal_force"], self.target_force
        force_err = abs(F - Ft) / Ft
        if self.task == "press":
            r = -force_err
        elif self.task == "roll":
            dx = self.scene.gantry()[0] - x0
            r = dx / (self.vx_max * self.ctrl_dt) - force_err \
                - 0.5 * abs(info["slip_velocity"]) / self.vx_max
        else:
            r = 0.0
        crushed = F > 80.0
        truncated = self.t >= self.max_steps
        terminated = bool(crushed or not np.isfinite(obs["proprio"]).all())
        return obs, float(r), terminated, truncated, info

    def close(self):
        if self._renderer is not None:
            self._renderer.close()


class TactileRoverEnv(_Base):
    metadata = {"render_modes": ["rgb_array"]}

    def __init__(self, task="traverse", material="tpu_95a", geometry="tpu", terrains=None,
                 layout="diff", control_hz=25, episode_seconds=20.0, image_size=240,
                 cfg: WheelConfig | None = None, seed=None, **scene_kw):
        assert task in ("traverse", "terrain_classify")
        self.task = task
        self.cfg = cfg or WheelConfig.make(material, geometry, pad_spheres=1)
        self.terrains = terrains or (["mixed"] if task == "terrain_classify" else
                                     [t for t in TERRAIN_NAMES if t != "texture_patchwork"])
        self.scene = RoverScene(self.cfg, terrain=self.terrains[0], layout=layout, **scene_kw)
        self.n_sub = max(1, round(1 / (control_hz * self.cfg.timestep)))
        self.ctrl_dt = self.n_sub * self.cfg.timestep
        self.max_steps = int(episode_seconds / self.ctrl_dt)
        self.image_size = image_size
        self.np_random = np.random.default_rng(seed)
        n, k = self.scene.skin.n, len(self.scene.sensors)
        SE = self.scene.mj.mjtObj.mjOBJ_SENSOR
        self._imu = {nm: (self.scene.model.sensor_adr[self.scene._id(SE, nm)],
                          self.scene.model.sensor_dim[self.scene._id(SE, nm)])
                     for nm in ("base_vel", "base_gyro", "base_acc", "base_quat")}
        if spaces is not None:
            self.observation_space = spaces.Dict({
                "tactile": spaces.Tuple([_tactile_space(n, image_size) for _ in range(k)]),
                "imu": spaces.Box(-np.inf, np.inf, (13,), np.float32),
                "wheels": spaces.Box(-np.inf, np.inf, (2 * k,), np.float32)})
            self.action_space = spaces.Box(-1.0, 1.0, (2,), np.float32)   # left, right

    def _sens(self, nm):
        a, d = self._imu[nm]
        return self.scene.data.sensordata[a:a + d]

    def _obs(self):
        S = self.scene.sensors
        imu = np.concatenate([self._sens("base_vel"), self._sens("base_gyro"),
                              self._sens("base_acc"), self._sens("base_quat")]).astype(np.float32)
        wheels = np.array([v for s in S for v in (s.wheel_speed() * s.forward_sign,
                                                   s.motor_torque() * s.forward_sign)], np.float32)
        return {"tactile": tuple(_tactile_obs(s, self.image_size) for s in S), "imu": imu,
                "wheels": wheels}

    def _info(self):
        p, q = self.scene.base_pose()
        t = self.scene.terrain
        lab = t.label_at(p[0]) if t.labels is not None else None
        return {"terrain": t.name, "terrain_label": None if lab is None else int(lab),
                "terrain_label_name": None if lab is None else t.label_names[int(lab)],
                "position": p, "quat": q, "material": self.cfg.material.name}

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.np_random = np.random.default_rng(seed)
        options = options or {}
        name = options.get("terrain", self.np_random.choice(self.terrains))
        self.scene.set_terrain(name, seed=int(self.np_random.integers(1 << 30)))
        self.scene.reset(yaw=float(self.np_random.uniform(-0.1, 0.1)))
        self.t = 0
        self.scene.step(int(0.3 / self.cfg.timestep))       # settle onto the ground
        return self._obs(), self._info()

    def step(self, action):
        a = np.clip(np.asarray(action, float), -1, 1) * self.cfg.max_wheel_speed
        self.scene.drive(a[0], a[1])
        x0 = self.scene.base_pose()[0][0]
        self.scene.step(self.n_sub)
        self.t += 1
        obs, info = self._obs(), self._info()
        p, q = info["position"], info["quat"]
        up_z = 1 - 2 * (q[1] ** 2 + q[2] ** 2)          # body z axis . world z
        vx = (p[0] - x0) / self.ctrl_dt
        speeds = obs["wheels"][0::2]
        slip = float(np.mean(np.abs(speeds * self.cfg.geometry.ball_r - vx)))
        torque = float(np.sum(np.abs(obs["wheels"][1::2])))
        r = vx - 0.3 * slip - 0.01 * torque - 0.05 * abs(float(obs["imu"][5]))
        half = self.scene.spec.meta["terrain_size"][0] / 2
        terminated = bool(up_z < 0.3 or abs(p[0]) > half - 0.15 or abs(p[1]) > half - 0.15
                          or not np.isfinite(p).all())
        truncated = self.t >= self.max_steps
        if self.task == "terrain_classify":
            r = vx if np.isfinite(vx) else 0.0
        return obs, float(r), terminated, truncated, info
