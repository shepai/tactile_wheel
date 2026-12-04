"""The 3D-printed texture set from github.com/shepai/3D-textures as heightmaps.

``Generator/Generator.py`` defines 20 surfaces z(x, y) on a 0.1 mm grid with x, y in
millimetres (one period of sin(x) = 2*pi mm) and exports them as 7 mm tall solid
blocks, ``objects/z{i}_surface.stl``. Texture id ``i`` here is the same ``i`` as in
those file names, so simulated and printed blocks share labels.

Heights are evaluated analytically (exact at any resolution, any bed size, any
phase), or rasterised from an STL with :func:`heightmap_from_stl` for your own
textures or 3D scans.
"""
from __future__ import annotations

import struct

import numpy as np

BLOCK_HEIGHT = 0.007                    # every printed block is 7 mm tall
BLOCK_SIZE = (0.0293, 0.0300)           # x, y extent of the printed blocks (m)


def _fourier(x, y, coef, harmonics, both):
    z = np.zeros_like(x)
    for ii in range(1, harmonics + 1, 2):
        a = coef(ii)
        z += a * np.sin(ii * x) + (a * np.sin(ii * y) if both else 0.0)
    return z


def _tri(ii):
    return (8 / np.pi ** 2) * ((-1) ** ((ii - 1) // 2)) / ii ** 2


def _sq(ii):
    return 4 / (np.pi * ii)


# (name, function of x_mm, y_mm -> z_mm); order = Generator.py `zs` list
TEXTURES = [
    ("z1_sine_x",         lambda x, y: np.sin(x)),
    ("z2_sine_xy",        lambda x, y: np.sin(x) + np.sin(y + np.pi / 2)),
    ("z3_triangle_xy",    lambda x, y: _fourier(x, y, _tri, 25, True)),
    ("z4_square_xy",      lambda x, y: _fourier(x, y, _sq, 101, True)),
    ("z5_triangle_x",     lambda x, y: _fourier(x, y, _tri, 25, False)),
    ("z6_square_x",       lambda x, y: _fourier(x, y, _sq, 101, False)),
    ("z8_ripples",        lambda x, y: np.sin(x + y) + 0.5 * np.cos(2 * x - 2 * y)),
    ("z9_rings",          lambda x, y: np.sin(np.sqrt(np.sin(x) ** 2 + np.cos(y) ** 2) * np.pi)),
    ("z10_diamond_grid",  lambda x, y: np.abs(np.sin(x)) + np.abs(np.cos(y))),
    ("z11_basketweave",   lambda x, y: np.sin(x) * np.sin(y) + 0.3 * np.cos(3 * x) * np.cos(3 * y)),
    ("z12_hexagonal",     lambda x, y: np.cos(x) + np.cos(0.5 * x + np.sqrt(3) / 2 * y)
                                       + np.cos(0.5 * x - np.sqrt(3) / 2 * y)),
    ("z13_sharp_ridges",  lambda x, y: 1.0 - np.abs(np.sin(x) * np.cos(y))),
    ("z14_chipped_rock",  lambda x, y: np.maximum(np.sin(x), np.cos(y))
                                       + 0.5 * np.minimum(np.sin(2 * x), np.cos(2 * y))),
    ("z15_sand_dunes",    lambda x, y: np.exp(np.sin(x)) * np.cos(y)),
    ("z16_dimples",       lambda x, y: -(np.sin(x / 2) ** 2 * np.cos(y / 2) ** 2) ** 0.5),
    ("z17_fish_scales",   lambda x, y: np.sin(x + np.sin(y)) * np.cos(y)),
    ("z18_knurled",       lambda x, y: np.arcsin(np.sin(x) * np.cos(y))),
    ("z19_swirl",         lambda x, y: np.sin(x + np.cos(y)) + np.cos(y + np.sin(x))),
    ("z20_chevron",       lambda x, y: np.arccos(np.cos(x + np.arcsin(np.sin(y))))),
    ("z21_coral",         lambda x, y: np.sin(x) * np.cos(y) + 0.5 * np.sin(2 * x + np.pi / 4)
                                       * np.cos(2 * y) + 0.25 * np.sin(4 * x) * np.sin(4 * y)),
]
N_TEXTURES = len(TEXTURES)
TEXTURE_NAMES = [n for n, _ in TEXTURES]


def texture_height_mm(tid: int, x_mm, y_mm, scale: float = 1.0):
    """Raw Generator.py surface height (mm) at (x, y) in mm. ``scale`` > 1 enlarges
    the pattern (and its amplitude) uniformly, e.g. for rover-scale terrain."""
    f = TEXTURES[tid][1]
    return scale * f(np.asarray(x_mm) / scale, np.asarray(y_mm) / scale)


def texture_heightmap(tid: int, size=(0.15, 0.06), res: float = 5e-4,
                      offset=(0.0, 0.0), rotation: float = 0.0, scale: float = 1.0,
                      block_height: float = BLOCK_HEIGHT):
    """Heightmap (m) of a texture bed of ``size`` (x, y metres), grid step ``res``.

    Heights follow the printed blocks: the highest point of the pattern is at
    ``block_height`` above the bed's underside (so the sensor can be lowered to the same
    relative depth on every texture). ``offset`` (m) and ``rotation`` (rad) move the
    pattern under the bed for data augmentation. Returns (H[ny, nx], xs, ys).
    """
    nx = int(round(size[0] / res)) + 1
    ny = int(round(size[1] / res)) + 1
    xs = np.linspace(-size[0] / 2, size[0] / 2, nx)
    ys = np.linspace(-size[1] / 2, size[1] / 2, ny)
    X, Y = np.meshgrid(xs, ys)
    c, s = np.cos(rotation), np.sin(rotation)
    Xr = c * X - s * Y + offset[0]
    Yr = s * X + c * Y + offset[1]
    z = texture_height_mm(tid, Xr * 1e3, Yr * 1e3, scale) * 1e-3
    # reference the top to the pattern's true maximum (not just this window)
    zmax = _pattern_max(tid, scale)
    H = block_height - (zmax - z)
    return H, xs, ys


_MAX_CACHE: dict = {}


def _pattern_max(tid: int, scale: float) -> float:
    key = (tid, scale)
    if key not in _MAX_CACHE:
        g = np.arange(0, 4 * np.pi * scale, 0.05)    # periodic patterns: 2 periods
        X, Y = np.meshgrid(g, g)
        Z = texture_height_mm(tid, X, Y, scale)
        best = Z.max()
        # refine around the highest coarse samples (square waves have narrow
        # Gibbs-overshoot peaks that a coarse grid misses)
        f = np.arange(-0.06, 0.0601, 0.002) * scale
        for k in np.argsort(Z.ravel())[-40:]:
            Xf, Yf = np.meshgrid(X.flat[k] + f, Y.flat[k] + f)
            best = max(best, texture_height_mm(tid, Xf, Yf, scale).max())
        _MAX_CACHE[key] = float(best) * 1e-3
    return _MAX_CACHE[key]


def texture_relief(tid: int, scale: float = 1.0) -> float:
    """Peak-to-valley depth (m) of a texture."""
    g = np.arange(0, 4 * np.pi * scale, 0.05)
    X, Y = np.meshgrid(g, g)
    z = texture_height_mm(tid, X, Y, scale)
    return float(z.max() - z.min()) * 1e-3


# ------------------------------------------------------------------ STL input --

def read_stl(path: str) -> np.ndarray:
    """Triangle vertices (n, 3, 3) of a binary or ASCII STL, in file units."""
    with open(path, "rb") as f:
        data = f.read()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n == len(data):
            rec = np.frombuffer(data[84:84 + 50 * n],
                                dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
            return rec["v"].astype(float)
    verts = [list(map(float, line.split()[1:4])) for line in data.decode(errors="ignore").splitlines()
             if line.strip().startswith("vertex")]
    return np.asarray(verts, float).reshape(-1, 3, 3)


def heightmap_from_stl(path: str, res: float = 5e-4, units: float = 1e-3,
                       block_height: float | None = BLOCK_HEIGHT):
    """Rasterise the top surface of an STL texture block (e.g. ``objects/z3_surface.stl``
    or a 3D scan) onto a regular grid. ``units`` converts file units to metres
    (STLs from Generator.py are in mm). Returns (H[ny, nx], xs, ys) centred on 0."""
    from scipy.interpolate import griddata

    v = read_stl(path).reshape(-1, 3) * units
    v = np.unique(np.round(v, 9), axis=0)
    zmin = v[:, 2].min()
    top = v[v[:, 2] > zmin + 1e-6]
    x0, x1 = top[:, 0].min(), top[:, 0].max()
    y0, y1 = top[:, 1].min(), top[:, 1].max()
    xs = np.arange(x0, x1 + 1e-9, res)
    ys = np.arange(y0, y1 + 1e-9, res)
    X, Y = np.meshgrid(xs, ys)
    # keep the highest vertex per (x, y) so side walls don't pull the surface down
    key = np.round(top[:, :2] / 1e-6).astype(np.int64)
    order = np.lexsort((-top[:, 2], key[:, 1], key[:, 0]))
    _, first = np.unique(key[order], axis=0, return_index=True)
    top = top[order][first]
    H = griddata(top[:, :2], top[:, 2], (X, Y), method="linear")
    H = np.where(np.isnan(H), griddata(top[:, :2], top[:, 2], (X, Y), method="nearest"), H)
    H = H - zmin
    if block_height is not None:
        H = H - H.max() + block_height
    return H, xs - (x0 + x1) / 2, ys - (y0 + y1) / 2
