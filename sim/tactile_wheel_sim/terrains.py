"""Procedural terrains for the rover, as heightmaps (metres).

Every generator returns a :class:`Terrain`: heights on a regular grid plus contact
properties. ``mixed`` lays several terrain types out in strips along +x and records a
per-strip label, for terrain classification while driving.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Optional

import numpy as np
from scipy.ndimage import gaussian_filter

from .textures import N_TEXTURES, texture_height_mm


@dataclass
class Terrain:
    name: str
    heights: np.ndarray            # (ny, nx), metres, row = y
    res: float                     # grid step (m)
    friction: float = 1.0          # multiplies the skin material's friction
    solref: tuple = (0.0, 1.0)     # (0, x) = keep the scene's default contact stiffness
    labels: Optional[np.ndarray] = None       # per-x-strip label ids (for `mixed`)
    label_edges: Optional[np.ndarray] = None  # x boundaries of the strips (m)
    label_names: list = field(default_factory=list)

    @property
    def size(self):
        ny, nx = self.heights.shape
        return ((nx - 1) * self.res, (ny - 1) * self.res)

    def height_at(self, x, y):
        """Bilinear height lookup; (0, 0) is the terrain centre."""
        H = self.heights
        ny, nx = H.shape
        sx, sy = self.size
        fx = np.clip((np.asarray(x) + sx / 2) / self.res, 0, nx - 1.000001)
        fy = np.clip((np.asarray(y) + sy / 2) / self.res, 0, ny - 1.000001)
        i0, j0 = fy.astype(int), fx.astype(int)
        ty, tx = fy - i0, fx - j0
        return ((1 - ty) * ((1 - tx) * H[i0, j0] + tx * H[i0, j0 + 1])
                + ty * ((1 - tx) * H[i0 + 1, j0] + tx * H[i0 + 1, j0 + 1]))

    def label_at(self, x):
        if self.labels is None:
            return None
        k = np.searchsorted(self.label_edges, x, side="right") - 1
        return self.labels[np.clip(k, 0, len(self.labels) - 1)]


def _grid(size, res):
    nx = int(round(size[0] / res)) + 1
    ny = int(round(size[1] / res)) + 1
    xs = np.linspace(-size[0] / 2, size[0] / 2, nx)
    ys = np.linspace(-size[1] / 2, size[1] / 2, ny)
    return np.meshgrid(xs, ys)


def _noise(shape, sigma_px, rng):
    n = gaussian_filter(rng.standard_normal(shape), sigma_px, mode="wrap")
    return n / (np.abs(n).max() + 1e-12)


def flat(size, res, rng, **kw):
    X, _ = _grid(size, res)
    return np.zeros_like(X)


def bumps(size, res, rng, n=None, height=(0.01, 0.035), width=(0.05, 0.15), **kw):
    X, Y = _grid(size, res)
    n = n or int(size[0] * size[1] * 12)
    H = np.zeros_like(X)
    for _ in range(n):
        cx, cy = rng.uniform(-size[0] / 2, size[0] / 2), rng.uniform(-size[1] / 2, size[1] / 2)
        h, w = rng.uniform(*height), rng.uniform(*width)
        H += h * np.exp(-((X - cx) ** 2 + (Y - cy) ** 2) / (2 * w * w))
    return H


def rough(size, res, rng, amplitude=0.02, octaves=((0.30, 1.0), (0.10, 0.5), (0.03, 0.25)), **kw):
    X, _ = _grid(size, res)
    H = np.zeros_like(X)
    for wavelength, a in octaves:
        H += a * _noise(X.shape, wavelength / res / 2, rng)
    return amplitude * H / np.abs(H).max()


def gravel(size, res, rng, amplitude=0.006, stone=0.012, **kw):
    X, _ = _grid(size, res)
    n = gaussian_filter(rng.standard_normal(X.shape), stone / res / 3)
    n = np.maximum(n, 0)                       # rounded stones on a flat bed
    return amplitude * n / (n.max() + 1e-12)


def steps(size, res, rng, height=(0.005, 0.02), length=(0.25, 0.6), **kw):
    X, _ = _grid(size, res)
    H = np.zeros_like(X)
    x, level = -size[0] / 2 + 0.5, 0.0
    while x < size[0] / 2:
        level = max(0.0, level + rng.choice([-1, 1]) * rng.uniform(*height))
        H[X >= x] = level
        x += rng.uniform(*length)
    return H


def stairs(size, res, rng, rise=0.02, run=0.25, n_up=5, **kw):
    X, _ = _grid(size, res)
    x0 = -size[0] / 2 + 0.6
    k = np.floor((X - x0) / run)
    up = np.clip(k + 1, 0, n_up)
    down = np.clip(2 * n_up - k, 0, n_up)
    return rise * np.where(k < n_up, up, down) * (X >= x0)


def ramp(size, res, rng, angle_deg=(4, 12), **kw):
    X, _ = _grid(size, res)
    a = np.radians(rng.uniform(*angle_deg))
    x0 = -size[0] / 2 + 0.6
    L = size[0] * 0.45
    return np.tan(a) * np.clip(X - x0, 0, L)


def waves(size, res, rng, amplitude=(0.008, 0.02), wavelength=(0.2, 0.5), **kw):
    X, Y = _grid(size, res)
    a, lam = rng.uniform(*amplitude), rng.uniform(*wavelength)
    th = rng.uniform(-0.4, 0.4)
    return a * (1 + np.sin(2 * np.pi * (np.cos(th) * X + np.sin(th) * Y) / lam))


def texture_patchwork(size, res, rng, patch=0.4, scale=4.0, textures=None, **kw):
    """Grid of the 3D-textures patterns, enlarged by ``scale`` so they survive the
    terrain resolution (scale 1 = the printed blocks, needs res <= 0.5 mm)."""
    X, Y = _grid(size, res)
    H = np.zeros_like(X)
    ids = list(textures) if textures is not None else list(range(N_TEXTURES))
    ix = np.floor((X + size[0] / 2) / patch).astype(int)
    iy = np.floor((Y + size[1] / 2) / patch).astype(int)
    pick = rng.choice(ids, size=(ix.max() + 1, iy.max() + 1))
    for a in range(ix.max() + 1):
        for b in range(iy.max() + 1):
            m = (ix == a) & (iy == b)
            z = texture_height_mm(int(pick[a, b]), X[m] * 1e3, Y[m] * 1e3, scale) * 1e-3
            H[m] = z - z.min()
    return H


GENERATORS: dict[str, tuple[Callable, float, tuple]] = {
    # name: (generator, friction multiplier, solref (0 = scene default))
    "flat": (flat, 1.0, (0.0, 1.0)),
    "bumps": (bumps, 1.0, (0.0, 1.0)),
    "rough": (rough, 1.0, (0.0, 1.0)),
    "gravel": (gravel, 0.8, (0.0, 1.0)),
    "steps": (steps, 1.0, (0.0, 1.0)),
    "stairs": (stairs, 1.0, (0.0, 1.0)),
    "ramp": (ramp, 1.0, (0.0, 1.0)),
    "waves": (waves, 1.0, (0.0, 1.0)),
    "sand": (rough, 0.6, (0.02, 1.0)),          # low friction, soft contact
    "ice": (flat, 0.15, (0.0, 1.0)),
    "foam": (flat, 1.1, (0.03, 1.0)),
    "texture_patchwork": (texture_patchwork, 1.0, (0.0, 1.0)),
}
TERRAIN_NAMES = list(GENERATORS)


def make_terrain(name: str, size=(3.0, 3.0), res=0.005, seed=None, **kw) -> Terrain:
    rng = np.random.default_rng(seed)
    if name == "mixed":
        return mixed(size, res, rng, **kw)
    gen, mu, solref = GENERATORS[name]
    extra = dict(amplitude=0.004, octaves=((0.08, 1.0), (0.02, 0.5))) if name == "sand" else {}
    extra.update(kw)
    H = gen(size, res, rng, **extra)
    return Terrain(name, H.astype(float), res, mu, solref)


def mixed(size, res, rng, names=None, strip=0.6, **kw) -> Terrain:
    """Strips of different terrains along +x (the rover drives through them)."""
    names = names or ["flat", "rough", "gravel", "bumps", "waves", "sand", "texture_patchwork"]
    X, _ = _grid(size, res)
    H = np.zeros_like(X)
    edges = np.arange(-size[0] / 2, size[0] / 2, strip)
    labels = rng.integers(0, len(names), len(edges))
    labels[0] = names.index("flat") if "flat" in names else labels[0]   # start on flat
    for k, x0 in enumerate(edges):
        gen, _, _ = GENERATORS[names[labels[k]]]
        extra = dict(amplitude=0.004, octaves=((0.08, 1.0), (0.02, 0.5))) if names[labels[k]] == "sand" else {}
        h = gen(size, res, rng, **extra)
        m = (X >= x0) & (X < x0 + strip)
        H[m] = h[m] - h[m].min()
    # small ramps between strips so the steps between them are drivable
    H = gaussian_filter(H, 0.01 / res) * 0.5 + H * 0.5
    return Terrain("mixed", H, res, 1.0, (0.0, 1.0), labels=labels, label_edges=edges,
                   label_names=list(names))
