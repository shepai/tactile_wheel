"""What the wheel looks like: the tread tyre, the drive parts from ``stl/`` and simple
gearbox / camera stand-ins. All positions are in the module frame (origin at the
ball centre, +z out through the front cap), matching tactile_ball_drive.scad's
assembly with z_module = z_assembly - gearbox_offset (81 mm).
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

from .interior import HUB
from .materials import BallGeometry
from .skin import SkinModel
from .textures import read_stl

ASSET_DIR = os.path.join(os.path.dirname(__file__), "assets")

# Assembly heights in tactile_ball_drive.scad (defaults), mm from the gearbox face:
# z_fl1 = 23 (axle_base top), z_hub0 = 27 (ring gear lip / hub back), z_ax_end = 43,
# z_cl0 = 33 (clamp segments). Each STL is exported in print orientation; these
# undo the export transforms (`part == ...` branch at the end of the .scad).
R180X = (0.0, 1.0, 0.0, 0.0)
IDENT = (1.0, 0.0, 0.0, 0.0)
DRIVE_PARTS = [
    # name,         turns?, assembly z (mm), quat,  rgba
    ("ring_gear",    True,  27.0, R180X, (0.27, 0.51, 0.71, 1)),   # SteelBlue
    ("hub",          True,  27.0, IDENT, (0.69, 0.77, 0.87, 1)),   # LightSteelBlue
    ("axle_base",    False, 23.0, R180X, (1.00, 0.65, 0.00, 1)),   # Orange
    ("axle_tube",    False, 43.0, R180X, (1.00, 0.55, 0.00, 1)),   # DarkOrange
]
# stl/camera_mount.stl in the repo is the sideways-camera export (cam_tilt = 90), while
# the sim's camera looks out along the axle (cam_tilt = 0), so a simple mount is drawn.
CLAMP = ("clamp", True, 33.0, IDENT, (0.25, 0.41, 0.88, 1))          # RoyalBlue, cast ball only

TYRE_RGBA = (0.20, 0.20, 0.22, 1.0)
CAP_RGBA = (0.05, 0.05, 0.05, 1.0)
GEARBOX_RGBA = (0.75, 0.75, 0.78, 1.0)


@dataclass
class SkinnedMesh:
    verts: np.ndarray    # (V,3) hub frame
    bones: np.ndarray    # (V,3) node id, HUB, or -2
    weights: np.ndarray  # (V,3)
    faces: np.ndarray    # (F,3)


def part_mesh(name: str, gearbox_offset: float = 0.081):
    """(verts (n,3,3) in metres, module frame) for one of DRIVE_PARTS / CLAMP."""
    spec = next(p for p in DRIVE_PARTS + [CLAMP] if p[0] == name)
    v = read_stl(os.path.join(ASSET_DIR, name + ".stl")) * 1e-3
    if spec[3] == R180X:
        v = v * np.array([1, -1, -1])
    v[..., 2] += spec[2] * 1e-3 - gearbox_offset
    return v


# ------------------------------------------------------------------ tyre ----

def groove_fraction(g: BallGeometry, p: np.ndarray, ramp: float = 6e-4) -> np.ndarray:
    """0..1 how far into a tread groove an outer-surface point is (smoothed edge)."""
    if g.tread_depth <= 0 or g.tread_count <= 0:
        return np.zeros(len(p))
    r = np.linalg.norm(p, axis=1)
    lat = np.arcsin(np.clip(p[:, 2] / r, -1, 1))
    band_lat = min(math.radians(85), (g.tread_width / 2) / g.ball_r)
    al = math.radians(g.chevron_angle)
    best = np.zeros(len(p))
    for k in range(g.tread_count):
        th = 2 * math.pi * k / g.tread_count
        c, s = math.cos(-th), math.sin(-th)
        x = c * p[:, 0] - s * p[:, 1]
        y = s * p[:, 0] + c * p[:, 1]
        z = p[:, 2]
        sg = np.where(z >= 0, 1.0, -1.0)
        dist = np.abs(y * math.cos(al) + sg * z * math.sin(al))
        f = np.clip((g.groove_w / 2 - dist) / ramp + 0.5, 0, 1) * (x > 0)
        best = np.maximum(best, f)
    edge = np.clip((band_lat - np.abs(lat)) * g.ball_r / ramp + 0.5, 0, 1)
    return best * edge


def bind_to_skin(s: SkinModel, dirs: np.ndarray):
    """Barycentric bone weights for directions (n,3) inside the node/anchor
    triangulation; points outside it are bound rigidly to the hub."""
    alld = np.vstack([s.dirs, s.anchor_dirs])
    ids = np.r_[np.arange(s.n), np.full(len(s.anchor_dirs), HUB)]
    F = s.faces
    A, B, C = alld[F[:, 0]], alld[F[:, 1]], alld[F[:, 2]]
    cen = A + B + C
    cen /= np.linalg.norm(cen, axis=1, keepdims=True)
    tree = cKDTree(cen)
    _, cand = tree.query(dirs, k=min(12, len(F)))
    bones = np.full((len(dirs), 3), -2)
    weights = np.zeros((len(dirs), 3))
    bones[:, 0], weights[:, 0] = HUB, 1.0
    n = np.cross(B - A, C - A)
    for j in range(cand.shape[1]):
        f = cand[:, j]
        nf = n[f]
        t = (nf * A[f]).sum(1) / np.einsum("ij,ij->i", nf, dirs)
        q = dirs * t[:, None]
        a, b, c = A[f], B[f], C[f]
        v0, v1, v2 = b - a, c - a, q - a
        d00, d01, d11 = (v0 * v0).sum(1), (v0 * v1).sum(1), (v1 * v1).sum(1)
        d20, d21 = (v2 * v0).sum(1), (v2 * v1).sum(1)
        den = d00 * d11 - d01 * d01
        wb = (d11 * d20 - d01 * d21) / den
        wc = (d00 * d21 - d01 * d20) / den
        wa = 1 - wb - wc
        inside = (t > 0) & (wa >= -1e-9) & (wb >= -1e-9) & (wc >= -1e-9) & (bones[:, 1] == -2)
        if inside.any():
            fi = F[f[inside]]
            w = np.stack([wa, wb, wc], 1)[inside]
            bb = ids[fi]
            # merge duplicate hub bones (two anchors in one face)
            for r in range(len(bb)):
                row = {}
                for bo, ww in zip(bb[r], w[r]):
                    row[int(bo)] = row.get(int(bo), 0.0) + max(ww, 0.0)
                tot = sum(row.values())
                ks = list(row)
                idx = np.nonzero(inside)[0][r]
                bones[idx] = ks + [-2] * (3 - len(ks))
                weights[idx] = [row[k] / tot for k in ks] + [0.0] * (3 - len(ks))
    return bones, weights


def build_tyre(g: BallGeometry, s: SkinModel, n_az: int = 240, step: float = 0.0016) -> SkinnedMesh:
    """Outer tread surface from the back cut to the front face, skinned to the nodes."""
    z_back = -g.cut_d
    z_front = g.front_d if g.front_d is not None else g.ball_r * 0.999
    lat0, lat1 = math.asin(z_back / g.ball_r), math.asin(z_front / g.ball_r)
    n_lat = max(8, int((lat1 - lat0) * g.ball_r / step))
    lat = np.linspace(lat0, lat1, n_lat + 1)
    az = np.arange(n_az) * 2 * math.pi / n_az
    L, Az = np.meshgrid(lat, az, indexing="ij")
    d = np.stack([np.cos(L) * np.cos(Az), np.cos(L) * np.sin(Az), np.sin(L)], -1).reshape(-1, 3)
    p = d * g.ball_r
    r = g.ball_r - g.tread_depth * groove_fraction(g, p)
    verts = d * r[:, None]
    # flat front face ring (TPU ball) and the cut face at the back
    rings = []
    if g.front_d is not None:
        rf_out = math.sqrt(g.ball_r ** 2 - g.front_d ** 2)
        rings.append(np.stack([rf_out * 0.93 * np.cos(az), rf_out * 0.93 * np.sin(az), np.full(n_az, g.front_d)], 1))
    bones, weights = bind_to_skin(s, d)
    V = [verts] + rings
    B = [bones] + [np.tile([HUB, -2, -2], (n_az, 1)) for _ in rings]
    W = [weights] + [np.tile([1.0, 0, 0], (n_az, 1)) for _ in rings]
    faces = []
    for i in range(n_lat):
        for j in range(n_az):
            a = i * n_az + j
            b = i * n_az + (j + 1) % n_az
            c, e = a + n_az, b + n_az
            faces += [[a, b, e], [a, e, c]]
    if rings:
        top = n_lat * n_az
        base = (n_lat + 1) * n_az
        for j in range(n_az):
            j2 = (j + 1) % n_az
            faces += [[top + j, top + j2, base + j2], [top + j, base + j2, base + j]]
    m = SkinnedMesh(np.vstack(V), np.vstack(B).astype(int), np.vstack(W), np.asarray(faces, int))
    # outward normals
    Vv = m.verts
    nrm = np.cross(Vv[m.faces[:, 1]] - Vv[m.faces[:, 0]], Vv[m.faces[:, 2]] - Vv[m.faces[:, 0]])
    cen = Vv[m.faces].mean(1)
    out = cen.copy()
    if rings:
        out[np.abs(cen[:, 2] - g.front_d) < 1e-6] = [0, 0, 1]
    flip = (nrm * out).sum(1) < 0
    m.faces[flip] = m.faces[flip][:, [0, 2, 1]]
    return m


# -------------------------------------------------------- simple solids ----

def cylinder_mesh(r: float, z0: float, z1: float, n: int = 48, centre=(0.0, 0.0)):
    """Closed cylinder along z as a triangle soup (n_tri, 3, 3)."""
    a = np.arange(n) * 2 * math.pi / n
    x, y = centre[0] + r * np.cos(a), centre[1] + r * np.sin(a)
    tris = []
    for k in range(n):
        k2 = (k + 1) % n
        p0, p1 = (x[k], y[k]), (x[k2], y[k2])
        tris += [[(*p0, z0), (*p1, z0), (*p1, z1)], [(*p0, z0), (*p1, z1), (*p0, z1)],
                 [(*centre, z1), (*p0, z1), (*p1, z1)], [(*centre, z0), (*p1, z0), (*p0, z0)]]
    return np.asarray(tris, float)


def vertex_normals(V: np.ndarray, F: np.ndarray) -> np.ndarray:
    """Area-weighted vertex normals, as MuJoCo computes them for skins."""
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    vn = np.zeros_like(V)
    for k in range(3):
        np.add.at(vn, F[:, k], n)
    return vn / (np.linalg.norm(vn, axis=1, keepdims=True) + 1e-15)


def still_extras(g: BallGeometry):
    """Gearbox, motor gears and camera (picture-only parts of the .scad)."""
    go = g.gearbox_offset
    out = [("gearbox", cylinder_mesh(0.035, -go - 0.06, -go), GEARBOX_RGBA)]
    cd = 0.021                                   # motor gear centres (ring R - pinion r)
    for ang in (135, 315):
        c = (cd * math.cos(math.radians(ang)), cd * math.sin(math.radians(ang)))
        out.append(("pinion", cylinder_mesh(0.011, -go + 0.002, -go + 0.012, 20, c), (0.3, 0.3, 0.3, 1)))
    out.append(("camera_mount", cylinder_mesh(0.019, -go + 0.043, -0.0256, 6), (1.0, 0.84, 0.0, 1)))
    out.append(("camera_board", cylinder_mesh(0.016 * 1.2, -0.0216, -0.02, 4), (0.2, 0.55, 0.35, 1)))
    out.append(("lens", cylinder_mesh(0.008, -0.02, 0.0, 24), (0.15, 0.15, 0.15, 1)))
    return out


def front_cap_mesh(g: BallGeometry):
    if g.front_d is None:
        return None
    ro = math.sqrt(g.ball_r ** 2 - g.front_d ** 2)
    return cylinder_mesh(ro - 0.0005, g.front_d, g.front_d + 0.002, 64)
