"""The inside of the ball as the camera sees it, following ``tpu_tread_ball.scad``:

* flex band: 308 triangular pockets (inset by ``rib_w``/2 from the rib centrelines,
  floors at ball_r - band_thickness) with ribs between them; the markers sit on
  the rib crossings;
* the smooth 3.5 mm wall elsewhere, with Fibonacci markers;
* the 45 degree roof in front and the snap-in front cap;
* the step down to the thick back rim and the screw flange / hub floor.

Every vertex is skinned to the skin nodes (barycentric weights inside a pocket),
so the pattern deforms with the simulated skin. Coordinates are in the hub frame.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .materials import BallGeometry
from .skin import SkinModel

HUB = -1


@dataclass
class InteriorMesh:
    verts: np.ndarray        # (V,3) hub frame, rest pose
    bones: np.ndarray        # (V,3) node index, HUB (-1), or -2 = unused
    weights: np.ndarray      # (V,3)
    surface: np.ndarray      # (F,3) ribs, smooth wall, roof, back rim
    pockets: np.ndarray      # (F,3) pocket walls and floors
    caps: np.ndarray         # (F,3) front cap and hub floor
    pocket_mouth: np.ndarray  # (T,3) vertex ids of each pocket's corners at the rib tops


def _ring(rho, z, n, phase=0.0):
    a = phase + np.arange(n) * 2 * np.pi / n
    return np.stack([rho * np.cos(a), rho * np.sin(a), np.full(n, z)], 1)


def build_interior(g: BallGeometry, s: SkinModel, ring_n: int = 72) -> InteriorMesh:
    r_in = g.r_in
    r_floor = g.ball_r - g.band_thickness
    V, B, W = [], [], []

    def add(p, bones, w):
        V.append(p)
        b = list(bones) + [-2] * (3 - len(bones))
        ww = list(w) + [0.0] * (3 - len(w))
        B.append(b)
        W.append(ww)
        return len(V) - 1

    N, A = s.n, len(s.anchor_dirs)
    node_v = [add(s.dirs[i] * r_in, [i], [1.0]) for i in range(N)]
    anch_v = [add(s.anchor_dirs[k] * r_in, [HUB], [1.0]) for k in range(A)]
    vid = np.array(node_v + anch_v)            # index in skin.faces -> vertex id

    surface, pockets, caps = [], [], []
    pocket_set = {tuple(sorted(t)) for t in s.pocket_tris}
    for f in s.faces:
        if tuple(sorted(f)) not in pocket_set:
            surface.append(vid[f])

    # --- pockets ---------------------------------------------------------------
    mouth_ids = []
    if len(s.pocket_tris):
        for t in s.pocket_tris:
            d = s.dirs[t]
            Lt = np.mean([np.linalg.norm(d[a] - d[b]) for a, b in ((0, 1), (1, 2), (2, 0))]) * r_in
            ins = Lt / (2 * math.sqrt(3))
            f_in = max(0.05, (ins - g.rib_w / 2) / ins)
            c = d.mean(0)
            mouth, floor, floor2 = [], [], []
            for k in range(3):
                q = c + (d[k] - c) * f_in
                q /= np.linalg.norm(q)
                w = np.full(3, (1 - f_in) / 3)
                w[k] += f_in
                mouth.append(add(q * r_in, t, w))
                floor.append(add(q * r_floor, t, w))
                floor2.append(add(q * r_floor, t, w))      # own copy: sharp floor edge
            mouth_ids.append(mouth)
            n0 = [node_v[i] for i in t]
            for k in range(3):                    # rib: trapezoid node->node->mouth->mouth
                k2 = (k + 1) % 3
                surface += [[n0[k], n0[k2], mouth[k2]], [n0[k], mouth[k2], mouth[k]]]
                pockets += [[mouth[k], mouth[k2], floor[k2]], [mouth[k], floor[k2], floor[k]]]
            pockets.append(floor2)

    # --- front roof + cap (TPU ball) ---------------------------------------------
    az = lambda p: np.arctan2(p[:, 1], p[:, 0])
    if g.h_roof is not None:
        front = np.where(s.anchor_dirs[:, 2] > 0)[0]
        front = front[np.argsort(az(s.anchor_dirs[front]))]
        base = [anch_v[k] for k in front]
        rf = g.front_opening_r
        top_p = _ring(rf, g.front_d, len(front), az(s.anchor_dirs[front])[0])
        top = [add(p, [HUB], [1.0]) for p in top_p]
        n = len(front)
        for k in range(n):
            k2 = (k + 1) % n
            surface += [[base[k], base[k2], top[k2]], [base[k], top[k2], top[k]]]
        cap_ring = [add(p, [HUB], [1.0]) for p in top_p]
        ctr = add(np.array([0, 0, g.front_d]), [HUB], [1.0])
        caps += [[cap_ring[k], cap_ring[(k + 1) % n], ctr] for k in range(n)]

    # --- back: ledge onto the thick rim, rim wall, flange / hub floor ---------------
    back = np.where(s.anchor_dirs[:, 2] < 0)[0]
    if len(back):
        back = back[np.argsort(az(s.anchor_dirs[back]))]
        n = len(back)
        ph = az(s.anchor_dirs[back])[0]
        r_band = g.ball_r - g.band_wall
        hb = g.h_back
        z_floor = -g.cut_d + g.flange_t
        ring0 = [anch_v[k] for k in back]
        rho1 = math.sqrt(max(r_band ** 2 - hb ** 2, 0))
        rho2 = math.sqrt(max(r_band ** 2 - z_floor ** 2, 0))
        rings = [ring0]
        if abs(np.linalg.norm(s.anchor_dirs[back[0]][:2] * r_in) - rho1) > 1e-4:
            rings.append([add(p, [HUB], [1.0]) for p in _ring(rho1, hb, n, ph)])
        rings.append([add(p, [HUB], [1.0]) for p in _ring(rho2, z_floor, n, ph)])
        for ra, rb in zip(rings[:-1], rings[1:]):
            for k in range(n):
                k2 = (k + 1) % n
                surface += [[ra[k], rb[k2], ra[k2]], [ra[k], rb[k], rb[k2]]]
        floor_ring = [add(p, [HUB], [1.0]) for p in _ring(rho2, z_floor, n, ph)]
        ctr = add(np.array([0, 0, z_floor]), [HUB], [1.0])
        caps += [[floor_ring[k], ctr, floor_ring[(k + 1) % n]] for k in range(n)]

    verts = np.asarray(V, float)
    mesh = InteriorMesh(verts, np.asarray(B, int), np.asarray(W, float),
                        np.asarray(surface, int).reshape(-1, 3), np.asarray(pockets, int).reshape(-1, 3),
                        np.asarray(caps, int).reshape(-1, 3), np.asarray(mouth_ids, int).reshape(-1, 3))
    _orient(mesh)
    return mesh


def _orient(m: InteriorMesh):
    """Wind every face so its normal points to the visible side: towards the camera
    at the centre, except pocket walls, which face the middle of their pocket."""
    V = m.verts
    for name in ("surface", "pockets", "caps"):
        F = getattr(m, name)
        if not len(F):
            continue
        a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
        n = np.cross(b - a, c - a)
        cen = (a + b + c) / 3
        target = -cen
        if name == "pockets":            # 7 faces per pocket: 6 walls, then the floor
            T = len(m.pocket_mouth)
            mid = np.repeat(V[m.pocket_mouth].mean(1), 7, axis=0)
            wall = np.tile(np.r_[np.ones(6, bool), False], T)
            target = np.where(wall[:, None], mid - cen, target)
        flip = (n * target).sum(1) < 0
        F[flip] = F[flip][:, [0, 2, 1]]


def skin_vertices(mesh: InteriorMesh, s: SkinModel, node_pos: np.ndarray, node_rot: np.ndarray,
                  hub_pos: np.ndarray, hub_rot: np.ndarray) -> np.ndarray:
    """Deformed vertex positions (same linear-blend skinning MuJoCo uses).
    node_pos (N,3)/node_rot (N,3,3) and hub_pos/hub_rot are body poses in any common
    frame; the result is in that frame."""
    P0 = s.node_positions()
    out = np.zeros_like(mesh.verts)
    for k in range(3):
        b, w = mesh.bones[:, k], mesh.weights[:, k]
        node = b >= 0
        if node.any():
            i = b[node]
            local = np.einsum("nji,nj->ni", s.frames[i], mesh.verts[node] - P0[i])
            out[node] += w[node, None] * (node_pos[i] + np.einsum("nij,nj->ni", node_rot[i], local))
        hub = b == HUB
        if hub.any():
            out[hub] += w[hub, None] * (hub_pos + mesh.verts[hub] @ hub_rot.T)
    return out
