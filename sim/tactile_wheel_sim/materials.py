"""Ball geometry and skin material presets.

Units are SI (metres, pascals, kg/m^3) everywhere in the simulator.

Geometry defaults are taken from ``tpu_tread_ball.scad`` / ``tactile_ball_drive.scad``
so the simulated ball has the printed TPU ball's wall thickness, flex band, tread and
marker layout. Material is independent of geometry: you can give the TPU-thickness
ball silicone properties (what you asked for), or use ``BallGeometry.silicone_cast()``
for the 10 mm cast silicone ball from ``tread_ball_mold.scad``.

Material numbers are approximate datasheet / literature values. Check them against the
datasheet of the exact filament or silicone you use and override as needed.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Optional


@dataclass(frozen=True)
class BallGeometry:
    """Shape of the tactile ball (all lengths in metres)."""

    ball_r: float = 0.075            # outer radius
    wall: float = 0.0035             # shell thickness away from the flex band
    band_thickness: float = 0.0021   # triangle panel thickness in the flex band
    cut_d: float = 0.050             # flat back cut, this far behind the centre
    band_len: float = 0.010          # thick back rim length (rigid, on the hub)
    front_d: Optional[float] = 0.058  # front opening face; None = closed front (cast ball)
    flex_band: float = 0.050         # height of the triangle zone, centred on the equator
    tri_side: float = 0.012          # nominal triangle size in the flex band
    rib_w: float = 0.002             # ribs between the triangular pockets
    flex_pockets: bool = True        # triangular pockets inside the flex band
    band_wall: float = 0.010         # thick back rim
    flange_t: float = 0.005          # screw flange inside the back
    marker_spacing: float = 0.007    # marker / node spacing outside the flex band
    tread_depth: float = 0.0012
    tread_width: float = 0.080
    tread_count: int = 20
    groove_w: float = 0.006
    chevron_angle: float = 30.0      # degrees
    gearbox_offset: float = 0.081    # ball centre in front of the gearbox face
    cup_r: float = 0.0635            # hub cup radius (Ø127)

    @classmethod
    def tpu(cls, **kw) -> "BallGeometry":
        """Printed TPU ball (tpu_tread_ball.scad defaults)."""
        return replace(cls(), **kw)

    @classmethod
    def silicone_cast(cls, **kw) -> "BallGeometry":
        """Cast silicone tread ball (tread_ball_mold.scad defaults): 10 mm wall,
        3 mm tread, closed front, no thin flex band."""
        g = cls(wall=0.010, band_thickness=0.010, tread_depth=0.003, front_d=None,
                flex_pockets=False, flange_t=0.0)
        return replace(g, **kw)

    # derived -------------------------------------------------------------
    @property
    def r_in(self) -> float:
        return self.ball_r - self.wall

    @property
    def h_back(self) -> float:
        """Axial height of the top of the rigid back rim (inside surface)."""
        return -self.cut_d + self.band_len

    @property
    def h_roof(self) -> Optional[float]:
        """Axial height where the 45 degree roof in front of the TPU ball starts.
        Above it the shell is treated as rigid (it never reaches the ground on flat
        terrain and is held by the snap-in front cap). None for a closed front."""
        if self.front_d is None:
            return None
        r_in, fd = self.r_in, self.front_d
        if fd < r_in / math.sqrt(2):
            return fd
        K = fd + math.sqrt(r_in * r_in - fd * fd)
        return (K - math.sqrt(2 * r_in * r_in - K * K)) / 2

    @property
    def front_opening_r(self) -> Optional[float]:
        if self.front_d is None:
            return None
        r_in, fd = self.r_in, self.front_d
        if fd < r_in / math.sqrt(2):
            return math.sqrt(max(r_in ** 2 - fd ** 2, 0.0))
        K = fd + math.sqrt(r_in * r_in - fd * fd)
        return K - fd


@dataclass(frozen=True)
class Material:
    """Linear-elastic skin material plus contact properties."""

    name: str
    youngs: float          # Pa (small-strain Young's modulus)
    poisson: float
    density: float         # kg/m^3
    friction: float        # sliding friction against printed PLA
    damping_ratio: float   # modal damping ratio used for the node joints
    notes: str = ""

    def with_(self, **kw) -> "Material":
        return replace(self, **kw)


# For the silicones, E is estimated from Smooth-On's quoted 100 % modulus using a
# neo-Hookean fit: sigma(100 %) = G (lambda - 1/lambda^2) = 1.75 G and E = 3 G.
MATERIALS = {
    "tpu_95a": Material("tpu_95a", 26e6, 0.45, 1210, 0.6, 0.15,
                        "TPU 95A filament, ~26 MPa tensile modulus"),
    "tpu_85a": Material("tpu_85a", 12e6, 0.45, 1190, 0.8, 0.20,
                        "TPU 85A (NinjaFlex-like), ~12 MPa"),
    "ecoflex_00_30": Material("ecoflex_00_30", 1.2e5, 0.49, 1070, 1.2, 0.10,
                              "Ecoflex 00-30, 100% modulus 69 kPa"),
    "dragonskin_10": Material("dragonskin_10", 2.6e5, 0.49, 1070, 1.0, 0.10,
                              "Dragon Skin 10, 100% modulus 152 kPa"),
    "dragonskin_30": Material("dragonskin_30", 1.0e6, 0.49, 1080, 0.9, 0.10,
                              "Dragon Skin 30, 100% modulus 593 kPa"),
}


def get_material(m) -> Material:
    if isinstance(m, Material):
        return m
    try:
        return MATERIALS[m]
    except KeyError:
        raise KeyError(f"unknown material {m!r}; choose from {sorted(MATERIALS)} "
                       "or pass a Material(...)") from None


def reissner_point_stiffness(E: float, nu: float, t: float, R: float) -> float:
    """Point-load stiffness (N/m) of a thin spherical shell (Reissner):
    delta = sqrt(3 (1 - nu^2)) / 4 * P R / (E t^2)."""
    return 4.0 * E * t * t / (R * math.sqrt(3.0 * (1.0 - nu * nu)))


def shell_bending_length(nu: float, t: float, R: float) -> float:
    """Characteristic length over which a point load spreads on the shell."""
    return math.sqrt(R * t) / (3.0 * (1.0 - nu * nu)) ** 0.25


@dataclass(frozen=True)
class WheelConfig:
    """Everything needed to build one tactile wheel module."""

    geometry: BallGeometry = field(default_factory=BallGeometry.tpu)
    material: Material = field(default_factory=lambda: MATERIALS["tpu_95a"])
    timestep: float = 2.5e-4         # physics step (s); the skin is tuned for it
    pad_spheres: int = 7             # contact spheres per node: 1 (fast) or 7 (finer)
    outer_nodes: bool = True         # compliant nodes outside the flex band too
    membrane_scale: Optional[float] = None   # None = auto (as stiff as dt allows)
    max_mass_scale: float = 16.0     # how far node inertia may be raised (armature,
                                     # adds no weight) before the membrane is softened
    stability: float = 1.0           # target omega_max * dt
    hub_mass: float = 0.15
    drive_mass: float = 0.45         # gearbox + motor + axle
    motor_torque: float = 2.0        # N m limit at the ball
    motor_kv: float = 2.0            # velocity servo gain (N m s/rad)
    max_wheel_speed: float = 12.0    # rad/s
    fisheye_fov_deg: float = 220.0
    # inside of the ball as the camera sees it (RGBA); black TPU, white paint
    inner_rgba: tuple = (0.10, 0.10, 0.11, 1.0)    # ribs and smooth wall
    pocket_rgba: tuple = (0.055, 0.055, 0.06, 1.0)  # pocket walls and floors (shadowed)
    cap_rgba: tuple = (0.02, 0.02, 0.02, 1.0)       # front cap, hub floor
    marker_rgba: tuple = (1.0, 1.0, 1.0, 1.0)
    visual_tyre: bool = True         # draw the outer tread tyre (a deforming skin)
    tyre_az: int = 240               # tyre mesh resolution around the ball
    camera_face_px: int = 256        # cubemap face resolution for rendered images

    @classmethod
    def make(cls, material="tpu_95a", geometry="tpu", **kw) -> "WheelConfig":
        mat = get_material(material)
        if isinstance(geometry, str):
            geometry = {"tpu": BallGeometry.tpu,
                        "silicone_cast": BallGeometry.silicone_cast}[geometry]()
        return cls(geometry=geometry, material=mat, **kw)
