"""Reading the tactile wheel in a compiled MuJoCo model."""
from __future__ import annotations

import numpy as np

from .fisheye import (CUBE_FACES, CubemapFisheye, marker_image, project_equidistant,
                      render_interior)
from .interior import build_interior, skin_vertices


class TactileWheelSensor:
    """Tactile readout for one wheel module (prefix e.g. ``"w0_"``).

    All marker / node quantities are in the still camera frame (OpenCV convention,
    origin at the ball centre), so they do not rotate with the ball: a marker sweeps
    round the image as the ball turns, exactly as on the real wheel.
    """

    def __init__(self, model, data, prefix: str, skin, cfg, forward_sign: float = 1.0):
        import mujoco
        self.mj = mujoco
        self.m, self.d, self.p, self.skin, self.cfg = model, data, prefix, skin, cfg
        self.forward_sign = forward_sign
        N = skin.n
        name2id = lambda t, n: mujoco.mj_name2id(model, t, n)
        J, B, S, SE = (mujoco.mjtObj.mjOBJ_JOINT, mujoco.mjtObj.mjOBJ_BODY,
                       mujoco.mjtObj.mjOBJ_SITE, mujoco.mjtObj.mjOBJ_SENSOR)
        self.node_qadr = np.array([[model.jnt_qposadr[name2id(J, f"{prefix}n{i}{a}")] for a in "xyz"]
                                   for i in range(N)])
        self.node_dadr = np.array([[model.jnt_dofadr[name2id(J, f"{prefix}n{i}{a}")] for a in "xyz"]
                                   for i in range(N)])
        self.node_body = np.array([name2id(B, f"{prefix}n{i}") for i in range(N)])
        self.marker_site = np.array([name2id(S, f"{prefix}m{i}") for i in range(N)])
        self.drive_body = name2id(B, f"{prefix}drive")
        self.hub_body = name2id(B, f"{prefix}hub")
        self.wheel_jnt = name2id(J, f"{prefix}wheel")
        self.motor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{prefix}motor")
        self.touch_adr = np.array([model.sensor_adr[name2id(SE, f"{prefix}touch{i}")] for i in range(N)])
        # geom -> node index (-1 = not a skin pad; -2 = rigid hub pad)
        self.geom_node = np.full(model.ngeom, -1, int)
        body_to_node = {b: i for i, b in enumerate(self.node_body)}
        for gi in range(model.ngeom):
            b = model.geom_bodyid[gi]
            if b in body_to_node:
                self.geom_node[gi] = body_to_node[b]
            elif b == self.hub_body and model.geom_contype[gi] == 2:
                self.geom_node[gi] = -2
        self.rest_markers_hub = skin.marker_positions()
        self._fisheye = None
        self.interior = build_interior(cfg.geometry, skin)
        self._kv = float(model.actuator_gainprm[self.motor, 0])

    # ------------------------------------------------------------- state --
    def node_displacement(self) -> np.ndarray:
        """(N,3) node displacement in each node's local frame (x along the rolling
        direction, y across, z outward normal). Pressing in gives negative z."""
        return self.d.qpos[self.node_qadr].copy()

    def node_velocity(self) -> np.ndarray:
        return self.d.qvel[self.node_dadr].copy()

    def touch(self) -> np.ndarray:
        """(N,) normal contact force per node from MuJoCo touch sensors (N)."""
        return self.d.sensordata[self.touch_adr].copy()

    def _cam(self):
        return self.d.xpos[self.drive_body], self.d.xmat[self.drive_body].reshape(3, 3)

    def markers_3d(self) -> np.ndarray:
        """(N,3) marker positions in the still camera frame (m)."""
        x, R = self._cam()
        return (self.d.site_xpos[self.marker_site] - x) @ R

    def rest_markers_3d(self) -> np.ndarray:
        """Where the markers would be with an undeformed skin at the current wheel angle."""
        a = self.wheel_angle()
        c, s = np.cos(a), np.sin(a)
        Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        return self.rest_markers_hub @ Rz.T

    def marker_displacement_3d(self) -> np.ndarray:
        return self.markers_3d() - self.rest_markers_3d()

    def markers_2d(self, size: int = 480, fov_deg: float | None = None) -> np.ndarray:
        """(N,2) fisheye pixel coordinates (NaN outside the field of view)."""
        return project_equidistant(self.markers_3d(), size, fov_deg or self.cfg.fisheye_fov_deg)

    def marker_dot_image(self, size: int = 480, radius: int = 3) -> np.ndarray:
        return marker_image(self.markers_2d(size), size, radius)

    def interior_vertices_3d(self) -> np.ndarray:
        """Deformed interior mesh (pockets, ribs, roof, cap) in the camera frame."""
        x, R = self._cam()
        nb = self.node_body
        node_pos = (self.d.xpos[nb] - x) @ R
        node_rot = np.einsum("ji,njk->nik", R, self.d.xmat[nb].reshape(-1, 3, 3))
        hub_pos = (self.d.xpos[self.hub_body] - x) @ R
        hub_rot = R.T @ self.d.xmat[self.hub_body].reshape(3, 3)
        return skin_vertices(self.interior, self.skin, node_pos, node_rot, hub_pos, hub_rot)

    def interior_image(self, size: int = 480) -> np.ndarray:
        """Fisheye image of the inside of the ball (triangle pockets, ribs, markers)
        without OpenGL: a software render of the same skinned mesh MuJoCo draws."""
        return render_interior(self.interior_vertices_3d(), self.interior, self.markers_3d(),
                               self.cfg, size)

    def wheel_angle(self) -> float:
        return float(self.d.qpos[self.m.jnt_qposadr[self.wheel_jnt]])

    def wheel_speed(self) -> float:
        return float(self.d.qvel[self.m.jnt_dofadr[self.wheel_jnt]])

    def motor_torque(self) -> float:
        return float(self.d.actuator_force[self.motor])

    def set_wheel_speed(self, omega: float):
        """Command the velocity servo (rad/s, + = drives the robot forward)."""
        self.d.ctrl[self.motor] = omega * self.forward_sign

    def set_passive(self, passive: bool = True):
        """Disable (True) or re-enable the motor so the ball free-rolls."""
        kv = 0.0 if passive else self._kv
        self.m.actuator_gainprm[self.motor, 0] = kv
        self.m.actuator_biasprm[self.motor, 2] = -kv

    def contact_forces(self) -> np.ndarray:
        """(N,3) total contact force on each node's pads, in the node's local frame
        (x shear along rolling, y shear across, z normal; pushing in is negative z)."""
        mj, m, d = self.mj, self.m, self.d
        F = np.zeros((self.skin.n, 3))
        f6 = np.zeros(6)
        for k in range(d.ncon):
            c = d.contact[k]
            n1, n2 = self.geom_node[c.geom1], self.geom_node[c.geom2]
            if n1 < 0 and n2 < 0:
                continue
            mj.mj_contactForce(m, d, k, f6)
            fw = c.frame.reshape(3, 3).T @ f6[:3]     # force on geom2, world frame
            for node, sgn in ((n1, -1.0), (n2, 1.0)):
                if node >= 0:
                    R = d.xmat[self.node_body[node]].reshape(3, 3)
                    F[node] += sgn * (R.T @ fw)
        return F

    def total_contact_force(self) -> np.ndarray:
        """World-frame force from the ground on the whole ball (skin + rigid rim)."""
        mj, m, d = self.mj, self.m, self.d
        tot = np.zeros(3)
        f6 = np.zeros(6)
        for k in range(d.ncon):
            c = d.contact[k]
            n1, n2 = self.geom_node[c.geom1], self.geom_node[c.geom2]
            if n1 == -1 and n2 == -1:
                continue
            mj.mj_contactForce(m, d, k, f6)
            fw = c.frame.reshape(3, 3).T @ f6[:3]
            tot += fw if n2 != -1 else -fw
        return tot

    # ------------------------------------------------------------ images --
    def render_fisheye(self, renderer, size: int = 480) -> np.ndarray:
        """Rendered fisheye image from inside the ball (needs an OpenGL context:
        set MUJOCO_GL=egl or osmesa when headless). ``renderer`` must be a
        mujoco.Renderer with height = width = cfg.camera_face_px."""
        fp = self.cfg.camera_face_px
        if self._fisheye is None or self._fisheye.size != size:
            self._fisheye = CubemapFisheye(fp, size, self.cfg.fisheye_fov_deg)
        faces = {}
        opt = self.mj.MjvOption()
        opt.sitegroup[:] = [1, 0, 0, 0, 0, 0]        # markers only, no debug sites
        opt.geomgroup[:] = [1, 0, 0, 0, 0, 0]        # hide drive parts, lens, contact pads
        for name in CUBE_FACES:
            renderer.update_scene(self.d, camera=f"{self.p}cam_{name}", scene_option=opt)
            faces[name] = renderer.render().copy()
        return self._fisheye.remap(faces)

    def observation(self, size: int = 480) -> dict:
        return dict(markers_2d=self.markers_2d(size), markers_3d=self.markers_3d(),
                    node_disp=self.node_displacement(), touch=self.touch(),
                    wheel_speed=np.array([self.wheel_speed() * self.forward_sign]),
                    motor_torque=np.array([self.motor_torque() * self.forward_sign]))
