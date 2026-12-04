"""Software (NumPy, no OpenGL) renders of the simulated wheel, for checking the model
against the OpenSCAD pictures and for headless previews:

* render_cutaway(): the wheel cut in half, like images/tpu_cutaway.png and
  images/tpu_on_drive.png, optionally with the skin deformed;
* render_inside(): a pinhole view from the camera position at the ball centre.
"""
from __future__ import annotations

import math

import numpy as np

from .interior import build_interior, skin_vertices
from .materials import WheelConfig
from .skin import SkinModel, build_skin
from .visuals import (CAP_RGBA, CLAMP, DRIVE_PARTS, TYRE_RGBA, build_tyre, front_cap_mesh,
                      part_mesh, still_extras, vertex_normals)

DIMGRAY = (0.41, 0.41, 0.41, 1.0)      # the .scad's tyre colour


class Raster:
    """Tiny flat-shaded z-buffer rasteriser (pinhole camera, x right, y down, z fwd)."""

    def __init__(self, W, H, f, bg=(1.0, 1.0, 1.0), light=(0.35, 0.45, 1.0), ambient=0.42):
        self.W, self.H, self.f = W, H, f
        self.img = np.ones((H, W, 3)) * np.asarray(bg, float)
        self.zb = np.full((H, W), np.inf)
        L = np.asarray(light, float)
        self.light = L / np.linalg.norm(L)
        self.ambient = ambient

    def _shade(self, n, view, rgb):
        diff = np.clip(-(n @ self.light), 0, 1)
        spec = np.clip((n * view).sum(-1), 0, 1) ** 12 * 0.15
        return np.clip(rgb * (self.ambient + 0.62 * diff)[..., None] + spec[..., None], 0, 1)

    def draw(self, tris: np.ndarray, rgb, near=1e-3, vnormals=None):
        """tris (n,3,3) camera frame; vnormals (n,3,3) optional per-vertex normals
        (smooth shading), else flat."""
        tris = np.asarray(tris, float)
        if not len(tris):
            return
        ok = (tris[..., 2] > near).all(1)
        tris = tris[ok]
        if vnormals is not None:
            vnormals = np.asarray(vnormals, float)[ok]
        if not len(tris):
            return
        rgb = np.asarray(rgb, float)[:3]
        n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-15
        view = -tris.mean(1)
        view /= np.linalg.norm(view, axis=1, keepdims=True)
        back = (n * view).sum(1) < 0
        n = np.where(back[:, None], -n, n)                           # two-sided
        if vnormals is None:
            col = np.repeat(self._shade(n, view, rgb)[:, None], 3, 1)
        else:
            vn = np.where(back[:, None, None], -vnormals, vnormals)
            vv = -tris / np.linalg.norm(tris, axis=2, keepdims=True)
            col = self._shade(vn, vv, rgb)
        u = self.f * tris[..., 0] / tris[..., 2] + self.W / 2
        v = self.f * tris[..., 1] / tris[..., 2] + self.H / 2
        iz = 1.0 / tris[..., 2]
        for k in range(len(tris)):
            x0 = max(int(np.floor(u[k].min())), 0); x1 = min(int(np.ceil(u[k].max())), self.W - 1)
            y0 = max(int(np.floor(v[k].min())), 0); y1 = min(int(np.ceil(v[k].max())), self.H - 1)
            if x0 > x1 or y0 > y1:
                continue
            px, py = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
            (ax, bx, cx), (ay, by, cy) = u[k], v[k]
            den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
            if abs(den) < 1e-12:
                continue
            w0 = ((by - cy) * (px - cx) + (cx - bx) * (py - cy)) / den
            w1 = ((cy - ay) * (px - cx) + (ax - cx) * (py - cy)) / den
            w2 = 1 - w0 - w1
            m = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
            if not m.any():
                continue
            depth = 1.0 / (w0 * iz[k, 0] + w1 * iz[k, 1] + w2 * iz[k, 2])
            sub = self.zb[y0:y1 + 1, x0:x1 + 1]
            m &= depth < sub
            sub[m] = depth[m]
            c = (w0[m, None] * col[k, 0] + w1[m, None] * col[k, 1] + w2[m, None] * col[k, 2])
            self.img[y0:y1 + 1, x0:x1 + 1][m] = c

    def image(self):
        return (np.clip(self.img, 0, 1) * 255).astype(np.uint8)


def _look_at(eye, target, up=(0, 0, 1)):
    """World->camera rotation (rows = camera x right, y down, z forward)."""
    f = np.asarray(target, float) - np.asarray(eye, float)
    f /= np.linalg.norm(f)
    r = np.cross(f, up); r /= np.linalg.norm(r)
    d = np.cross(f, r)
    return np.stack([r, d, f])


def _octahedra(P, r):
    o = np.array([[r, 0, 0], [-r, 0, 0], [0, r, 0], [0, -r, 0], [0, 0, r], [0, 0, -r]])
    F = [(0, 2, 4), (2, 1, 4), (1, 3, 4), (3, 0, 4), (2, 0, 5), (1, 2, 5), (3, 1, 5), (0, 3, 5)]
    return np.concatenate([np.stack([P + o[a], P + o[b], P + o[c]], 1) for a, b, c in F])


def wheel_triangles(cfg: WheelConfig, skin: SkinModel | None = None, node_disp=None,
                    drive=True, markers=True, interior_rgba=None, tyre_rgba=DIMGRAY,
                    pocket_rgba=None):
    """All coloured triangles of one wheel module, module frame, rest or deformed.
    node_disp: (N,3) node displacements in node frames (e.g. sensor.node_displacement())."""
    g = cfg.geometry
    skin = skin or build_skin(cfg)
    P = skin.node_positions()
    if node_disp is not None:
        P = P + np.einsum("nij,nj->ni", skin.frames, node_disp)
    I3 = np.eye(3)
    out = []
    tyre = build_tyre(g, skin)
    tv = skin_vertices(tyre, skin, P, skin.frames, np.zeros(3), I3)
    out.append((tv[tyre.faces], tyre_rgba, vertex_normals(tv, tyre.faces)[tyre.faces]))
    inner = build_interior(g, skin)
    iv = skin_vertices(inner, skin, P, skin.frames, np.zeros(3), I3)
    ic = interior_rgba or tyre_rgba
    for F, c in ((inner.surface, ic), (inner.pockets, pocket_rgba or ic)):
        if len(F):
            out.append((iv[F], c, vertex_normals(iv, F)[F]))
    if len(inner.caps):
        out.append((iv[inner.caps], CAP_RGBA, None))
    cap = front_cap_mesh(g)
    if cap is not None:
        out.append((cap, CAP_RGBA, None))
    if markers:
        mk = P + np.einsum("nij,nj->ni", skin.frames, skin.marker_local)
        out.append((_octahedra(mk, 0.0013), (1, 1, 1, 1), None))
    if drive:
        parts = list(DRIVE_PARTS) + ([CLAMP] if not g.flex_pockets else [])
        for name, _, _, _, rgba in parts:
            if name == "clamp":
                v = part_mesh(name, g.gearbox_offset)
                for k in range(3):
                    a = 2 * math.pi * k / 3
                    R = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
                    out.append((v @ R.T, rgba, None))
            else:
                out.append((part_mesh(name, g.gearbox_offset), rgba, None))
        for _, tris, rgba in still_extras(g):
            out.append((tris, rgba, None))
    return out


def render_cutaway(cfg: WheelConfig | None = None, skin=None, node_disp=None, size=(900, 1000),
                   view=(-1.0, -0.35, 0.28), distance=0.40, cut=True, drive=True, markers=True,
                   supersample=2, fov_deg=32.0, target=(0.0, 0.0, -0.02),
                   pocket_rgba=(0.30, 0.30, 0.31, 1.0)):
    """The wheel cut in half (the half facing the viewer removed), axle vertical
    like the .scad section pictures. Returns an RGB uint8 image."""
    cfg = cfg or WheelConfig()
    W, H = size[0] * supersample, size[1] * supersample
    f = (H / 2) / math.tan(math.radians(fov_deg / 2))
    target = np.asarray(target, float)
    eye = target + distance * np.asarray(view, float) / np.linalg.norm(view)
    R = _look_at(eye, target)
    ras = Raster(W, H, f)
    cut_n = np.asarray(view, float).copy(); cut_n[2] = 0; cut_n /= np.linalg.norm(cut_n)
    for tris, rgba, vn in wheel_triangles(cfg, skin, node_disp, drive, markers, pocket_rgba=pocket_rgba):
        if cut:
            keep = (tris.mean(1) @ cut_n) < 0
            tris = tris[keep]
            vn = None if vn is None else vn[keep]
        ras.draw((tris - eye) @ R.T, rgba, vnormals=None if vn is None else vn @ R.T)
    img = ras.image()
    if supersample > 1:
        img = img.reshape(size[1], supersample, size[0], supersample, 3).mean((1, 3)).astype(np.uint8)
    return img


def render_inside(cfg: WheelConfig | None = None, skin=None, node_disp=None, look=(0, 1, 0.35),
                  size=(800, 800), fov_deg=100.0, supersample=2):
    """Pinhole view from the camera position (ball centre). Default looks down and
    forward at the contact patch, where the triangle band is."""
    cfg = cfg or WheelConfig()
    W, H = size[0] * supersample, size[1] * supersample
    f = (W / 2) / math.tan(math.radians(fov_deg / 2))
    R = _look_at(np.zeros(3), np.asarray(look, float), up=(0, 0, 1) if abs(look[2]) < 0.9 else (1, 0, 0))
    ras = Raster(W, H, f, bg=(0, 0, 0), light=(0.45, -0.35, 1.0), ambient=0.25)
    gain = 3.2           # the sim's dark TPU colours, brightened for display
    inner = tuple(min(1.0, c * gain) for c in cfg.inner_rgba[:3]) + (1,)
    pocket = tuple(min(1.0, c * gain) for c in cfg.pocket_rgba[:3]) + (1,)
    for tris, rgba, vn in wheel_triangles(cfg, skin, node_disp, drive=False, markers=True,
                                          interior_rgba=inner, pocket_rgba=pocket):
        ras.draw(tris @ R.T, rgba, vnormals=None if vn is None else vn @ R.T)
    img = ras.image()
    if supersample > 1:
        img = img.reshape(size[1], supersample, size[0], supersample, 3).mean((1, 3)).astype(np.uint8)
    return img
