"""Discrete skin model of the tactile ball (pure NumPy / SciPy, no MuJoCo needed).

The ball's shell is represented by *nodes*, one per marker of the printed TPU ball:

* flex band (|h| <= flex_band/2): nodes on the rib crossings of the triangle lattice,
  laid out exactly as in ``tpu_tread_ball.scad`` (~200 nodes);
* elsewhere: Fibonacci points at ``marker_spacing`` (~190 nodes), as in the .scad;
* rigid *anchors* on the back rim and (TPU ball) at the start of the front roof.

Each node is a body on the turning hub with three slide joints (radial + 2 tangential)
in its local frame (x = rolling/circumferential, y = axial-ish, z = outward normal).

Stiffness:
* radial anchor springs + fixed tendons between neighbouring radial joints form a
  discrete "plate on a foundation". Their values are solved so that the point-load
  stiffness at every node equals Reissner's thin-shell result for the material and
  local thickness, and the load spreads over the shell's bending length;
* spatial tendons along every lattice edge give in-plane (membrane) stiffness
  k = sqrt(3)/2 * E * t, the triangular-lattice equivalent of a sheet.

Explicit springs need omega_max * dt < 2, and a TPU membrane is very stiff, so the
node inertia is raised with joint armature (no extra weight) up to ``max_mass_scale``
and, if that is not enough, the membrane is softened. Everything applied is reported
in ``SkinModel.info``.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from scipy import sparse
from scipy.sparse.linalg import eigsh
from scipy.spatial import ConvexHull

from .materials import (BallGeometry, Material, WheelConfig, reissner_point_stiffness,
                        shell_bending_length)

GOLDEN_ANGLE = math.radians(137.50776)


# --------------------------------------------------------------------- layout --

def band_lattice(g: BallGeometry):
    """Rib-crossing nodes of the flex band, (s, h) layout from tpu_tread_ball.scad.
    Returns unit directions (n,3) and the lattice edge length."""
    r_in = g.r_in
    hb = g.flex_band / 2
    n_col = 2 * round(2 * math.pi * r_in / (0.866 * g.tri_side) / 2)
    dx = 2 * math.pi * r_in / n_col
    Lt = dx / 0.866
    n_row = math.ceil(hb / Lt) + 1
    pts, keys = [], {}
    for j in range(n_col):
        for i in range(-n_row, n_row + 1):
            h = (i + (j % 2) / 2) * Lt
            if abs(h) <= hb + 1e-12:
                a = j * dx / r_in
                rr = math.sqrt(r_in * r_in - h * h)
                keys[(j, 2 * i + j % 2)] = len(pts)
                pts.append([rr * math.cos(a), rr * math.sin(a), h])
    p = np.asarray(pts, float)
    # the .scad's band_tris: two triangles per (column, row), kept if all corners are in
    tris = []
    for j in range(n_col):
        jn = (j + 1) % n_col
        for i in range(-n_row, n_row + 1):
            kL, kR = 2 * i + j % 2, 2 * i + (j + 1) % 2
            for t in (((j, kL), (j, kL + 2), (jn, kL + 1)),
                      ((jn, kR), (jn, kR + 2), (j, kR + 1))):
                if all(c in keys for c in t):
                    tris.append([keys[c] for c in t])
    band_lattice.tris = np.asarray(tris, int).reshape(-1, 3)
    return p / np.linalg.norm(p, axis=1, keepdims=True), Lt


def fibonacci_nodes(g: BallGeometry, h_lo: float, h_hi: float, exclude_band: float):
    """Fibonacci points on the inner sphere between axial heights h_lo..h_hi (metres),
    skipping |h| < exclude_band. Same construction as the .scad markers."""
    r_in, sp = g.r_in, g.marker_spacing
    n_all = round(4 * math.pi * r_in * r_in / (sp * sp * math.sqrt(3) / 2))
    i = np.arange(n_all)
    hu = 1 - 2 * (i + 0.5) / n_all
    s = np.sqrt(1 - hu * hu)
    a = i * GOLDEN_ANGLE
    keep = (hu * r_in > h_lo) & (hu * r_in < h_hi) & (np.abs(hu * r_in) > exclude_band)
    d = np.stack([s * np.cos(a), s * np.sin(a), hu], 1)[keep]
    return d


def ring(g: BallGeometry, h: float, spacing: float):
    rho = math.sqrt(max(g.r_in ** 2 - h * h, 0.0))
    n = max(8, round(2 * math.pi * rho / spacing))
    a = np.arange(n) * 2 * math.pi / n
    p = np.stack([rho * np.cos(a), rho * np.sin(a), np.full(n, h)], 1)
    return p / np.linalg.norm(p, axis=1, keepdims=True)


def local_frames(dirs: np.ndarray) -> np.ndarray:
    """(n,3,3) rotation matrices whose columns are x = circumferential (rolling
    direction about the axle), y = z cross x, z = outward normal."""
    z = dirs
    x = np.stack([-z[:, 1], z[:, 0], np.zeros(len(z))], 1)
    nx = np.linalg.norm(x, axis=1)
    bad = nx < 1e-6                                     # at the poles
    x[bad] = np.array([1.0, 0.0, 0.0])
    x -= (x * z).sum(1, keepdims=True) * z
    x /= np.linalg.norm(x, axis=1, keepdims=True)
    y = np.cross(z, x)
    return np.stack([x, y, z], 2)


def in_groove(g: BallGeometry, p: np.ndarray) -> np.ndarray:
    """True where an outer-surface point p (n,3) lies in a tread groove. Mirrors the
    chevron() / grooves() modules of the .scad files."""
    if g.tread_depth <= 0 or g.tread_count <= 0:
        return np.zeros(len(p), bool)
    r = np.linalg.norm(p, axis=1)
    lat = np.arcsin(np.clip(p[:, 2] / r, -1, 1))
    band_lat = min(math.radians(85), (g.tread_width / 2) / g.ball_r)
    zone = np.abs(lat) <= band_lat
    al = math.radians(g.chevron_angle)
    res = np.zeros(len(p), bool)
    for k in range(g.tread_count):
        th = 2 * math.pi * k / g.tread_count
        c, s = math.cos(-th), math.sin(-th)
        x = c * p[:, 0] - s * p[:, 1]
        y = s * p[:, 0] + c * p[:, 1]
        z = p[:, 2]
        sg = np.where(z >= 0, 1.0, -1.0)
        res |= (x > 0) & (np.abs(y * math.cos(al) + sg * z * math.sin(al)) <= g.groove_w / 2)
    return res & zone


def quat_from_mat(R: np.ndarray) -> np.ndarray:
    """MuJoCo-order (w, x, y, z) quaternion from a rotation matrix."""
    m = R
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.asarray(q)
    return q / np.linalg.norm(q) * (1 if q[0] >= 0 else -1)


# ---------------------------------------------------------------- the model --

@dataclass
class SkinModel:
    dirs: np.ndarray           # (N,3) node unit directions (hub frame)
    r_mid: np.ndarray          # (N,) node radius (mid-surface)
    thickness: np.ndarray      # (N,)
    spacing: np.ndarray        # (N,)
    region: np.ndarray         # (N,) 0 = flex band, 1 = outer shell
    frames: np.ndarray         # (N,3,3)
    anchor_dirs: np.ndarray    # (A,3)
    anchor_r: np.ndarray       # (A,)
    edges: np.ndarray          # (E,2) node-node
    anchor_edges: np.ndarray   # (Ea,2) [node, anchor]
    faces: np.ndarray          # (F,3) indices into concat(nodes, anchors)
    ka: np.ndarray             # radial anchor stiffness (N,)
    kt: np.ndarray             # tangential anchor stiffness (N,)
    kc: np.ndarray             # radial coupling per node-node edge (E,)
    kc_anchor: np.ndarray      # (Ea,) folded into ka for the node
    kmem: np.ndarray           # membrane stiffness per node-node edge (E,)
    kmem_anchor: np.ndarray    # (Ea,)
    mass: np.ndarray           # physical node mass (N,)
    armature: np.ndarray       # extra inertia per slide joint (N,)
    damping: np.ndarray        # (N,3) joint damping x, y, z
    pads: list                 # per node: (P,3) pad centres in node frame
    pad_radius: np.ndarray     # (N,)
    anchor_pads: np.ndarray    # (A,3) rigid pad centres in hub frame
    anchor_pad_radius: float
    marker_local: np.ndarray   # (N,3) marker position in node frame (inner surface)
    pocket_tris: np.ndarray = None   # (T,3) node triples of the flex-band triangles
    info: dict = field(default_factory=dict)

    @property
    def n(self) -> int:
        return len(self.dirs)

    def node_positions(self) -> np.ndarray:
        return self.dirs * self.r_mid[:, None]

    def anchor_positions(self) -> np.ndarray:
        return self.anchor_dirs * self.anchor_r[:, None]

    def marker_positions(self) -> np.ndarray:
        """Rest marker positions in the hub frame (inner surface)."""
        return self.node_positions() + np.einsum("nij,nj->ni", self.frames, self.marker_local)


def _stiffness_matrix(s: SkinModel, mem_scale: float) -> sparse.csr_matrix:
    """Full 3N x 3N stiffness of the node lattice (local joint coordinates)."""
    N = s.n
    rows, cols, vals = [], [], []

    def add(i, j, v):
        rows.append(i); cols.append(j); vals.append(v)

    kc_node = s.ka.copy()
    np.add.at(kc_node, s.anchor_edges[:, 0], s.kc_anchor)
    for i in range(N):
        add(3 * i, 3 * i, s.kt[i]); add(3 * i + 1, 3 * i + 1, s.kt[i])
        add(3 * i + 2, 3 * i + 2, kc_node[i])
    for (i, j), k in zip(s.edges, s.kc):
        zi, zj = 3 * i + 2, 3 * j + 2
        add(zi, zi, k); add(zj, zj, k); add(zi, zj, -k); add(zj, zi, -k)
    P = s.node_positions()
    for (i, j), k in zip(s.edges, s.kmem * mem_scale):
        e = P[j] - P[i]; e /= np.linalg.norm(e)
        g = np.concatenate([-(s.frames[i].T @ e), s.frames[j].T @ e])
        idx = np.r_[3 * i:3 * i + 3, 3 * j:3 * j + 3]
        G = k * np.outer(g, g)
        for a in range(6):
            for b in range(6):
                add(idx[a], idx[b], G[a, b])
    A = s.anchor_positions()
    for (i, a), k in zip(s.anchor_edges, s.kmem_anchor * mem_scale):
        e = A[a] - P[i]; e /= np.linalg.norm(e)
        g = s.frames[i].T @ e
        G = k * np.outer(g, g)
        for a_ in range(3):
            for b_ in range(3):
                add(3 * i + a_, 3 * i + b_, G[a_, b_])
    return sparse.csr_matrix((vals, (rows, cols)), shape=(3 * N, 3 * N))


def _omega_max(K: sparse.csr_matrix, m_dof: np.ndarray) -> float:
    d = 1.0 / np.sqrt(m_dof)
    A = sparse.diags(d) @ K @ sparse.diags(d)
    lam = eigsh(A, k=1, which="LA", return_eigenvectors=False, tol=1e-4)[0]
    return math.sqrt(max(lam, 0.0))


def build_skin(cfg: WheelConfig) -> SkinModel:
    g: BallGeometry = cfg.geometry
    mat: Material = cfg.material
    E, nu, rho = mat.youngs, mat.poisson, mat.density

    # --- nodes -----------------------------------------------------------
    band, Lt = band_lattice(g)
    band_tris = band_lattice.tris
    hb = g.flex_band / 2
    sp = g.marker_spacing
    h_lo = g.h_back + sp / 2
    h_roof = g.h_roof
    h_hi = (h_roof - sp / 2) if h_roof is not None else g.r_in * 0.999
    if cfg.outer_nodes:
        outer = fibonacci_nodes(g, h_lo, h_hi, hb + sp / 2)
    else:
        outer = np.zeros((0, 3))
    dirs = np.vstack([band, outer])
    region = np.r_[np.zeros(len(band), int), np.ones(len(outer), int)]
    spacing = np.where(region == 0, Lt, sp)
    thickness = np.where(region == 0, g.band_thickness, g.wall)
    r_mid = g.ball_r - thickness / 2
    N = len(dirs)

    # --- rigid anchors (back rim, front roof, and band edges if no outer nodes)
    anchor_h = [g.h_back]
    if h_roof is not None:
        anchor_h.append(h_roof)
    if not cfg.outer_nodes:
        anchor_h = [-(hb + Lt / 2), hb + Lt / 2]
    anchor_dirs = np.vstack([ring(g, h, sp) for h in anchor_h])
    anchor_r = np.full(len(anchor_dirs), g.ball_r - g.wall / 2)
    Na = len(anchor_dirs)

    # --- connectivity: spherical Delaunay = convex hull of unit directions --
    alld = np.vstack([dirs, anchor_dirs])
    allsp = np.r_[spacing, np.full(Na, sp)]
    hull = ConvexHull(alld)
    tri = hull.simplices
    R0 = g.ball_r

    def ok(i, j):
        L = np.linalg.norm(alld[i] - alld[j]) * R0
        return L <= 1.9 * max(allsp[i], allsp[j])

    faces, edge_set = [], set()
    for t in tri:
        a, b, c = map(int, t)
        if ok(a, b) and ok(b, c) and ok(c, a):
            # orient faces so their normals point inward (towards the camera)
            n = np.cross(alld[b] - alld[a], alld[c] - alld[a])
            if n @ (alld[a] + alld[b] + alld[c]) > 0:
                b, c = c, b
            faces.append([a, b, c])
            for u, v in ((a, b), (b, c), (c, a)):
                edge_set.add((min(u, v), max(u, v)))
    faces = np.asarray(faces, int)
    edges, aedges = [], []
    for u, v in sorted(edge_set):
        if u < N and v < N:
            edges.append([u, v])
        elif u < N <= v:
            aedges.append([u, v - N])
        elif v < N <= u:
            aedges.append([v, u - N])
    edges = np.asarray(edges, int).reshape(-1, 2)
    aedges = np.asarray(aedges, int).reshape(-1, 2)

    # --- node areas and masses -------------------------------------------
    P_all = alld * np.r_[r_mid, anchor_r][:, None]
    area = np.zeros(N + Na)
    for a, b, c in faces:
        A = 0.5 * np.linalg.norm(np.cross(P_all[b] - P_all[a], P_all[c] - P_all[a]))
        area[[a, b, c]] += A / 3
    area_n = np.maximum(area[:N], 0.5 * spacing ** 2)
    mass = rho * thickness * area_n

    # --- radial stiffness, calibrated to Reissner point stiffness ---------
    k_pt = np.array([reissner_point_stiffness(E, nu, t, r) for t, r in zip(thickness, r_mid)])
    ell = np.array([shell_bending_length(nu, t, r) for t, r in zip(thickness, r_mid)])
    Le = np.linalg.norm(P_all[edges[:, 0]] - P_all[edges[:, 1]], axis=1) if len(edges) else np.zeros(0)
    beta = ((ell[edges[:, 0]] + ell[edges[:, 1]]) / 2 / np.maximum(Le, 1e-9)) ** 2 if len(edges) else Le
    La = np.linalg.norm(P_all[aedges[:, 0]] - P_all[N + aedges[:, 1]], axis=1) if len(aedges) else np.zeros(0)
    beta_a = (ell[aedges[:, 0]] / np.maximum(La, 1e-9)) ** 2 if len(aedges) else La

    ka = k_pt / 4
    for _ in range(40):
        kc = beta * np.sqrt(ka[edges[:, 0]] * ka[edges[:, 1]]) if len(edges) else np.zeros(0)
        kca = beta_a * ka[aedges[:, 0]] if len(aedges) else np.zeros(0)
        diag = ka.copy()
        np.add.at(diag, aedges[:, 0], kca)
        np.add.at(diag, edges[:, 0], kc)
        np.add.at(diag, edges[:, 1], kc)
        Kr = sparse.csr_matrix((kc, (edges[:, 0], edges[:, 1])), shape=(N, N))
        Kr = sparse.diags(diag) - Kr - Kr.T
        comp = np.diag(np.linalg.inv(Kr.toarray()))
        ratio = k_pt * comp
        ka = ka * ratio ** 0.8
        if np.max(np.abs(ratio - 1)) < 1e-3:
            break
    kc = beta * np.sqrt(ka[edges[:, 0]] * ka[edges[:, 1]]) if len(edges) else np.zeros(0)
    kca = beta_a * ka[aedges[:, 0]] if len(aedges) else np.zeros(0)

    # --- membrane -------------------------------------------------------------
    t_e = (thickness[edges[:, 0]] + thickness[edges[:, 1]]) / 2 if len(edges) else np.zeros(0)
    kmem = math.sqrt(3) / 2 * E * t_e
    kmem_a = math.sqrt(3) / 2 * E * thickness[aedges[:, 0]] if len(aedges) else np.zeros(0)
    kt = 0.05 * ka

    # --- pads, markers ----------------------------------------------------------
    pads, pad_r = [], np.zeros(N)
    frames = local_frames(dirs)
    for i in range(N):
        s_i = spacing[i]
        if cfg.pad_spheres == 1:
            rp = 0.45 * s_i
            loc = np.zeros((1, 3))
        elif cfg.pad_spheres == 7:
            rp = 0.21 * s_i
            ang = np.arange(6) * math.pi / 3
            rc = 0.31 * s_i
            loc = np.vstack([[0, 0, 0], np.stack([rc * np.cos(ang), rc * np.sin(ang), 0 * ang], 1)])
        else:
            raise ValueError("pad_spheres must be 1 or 7")
        # project onto the outer surface, then sink by the pad radius (and the tread)
        world = dirs[i] * g.ball_r + loc @ frames[i].T
        world = world / np.linalg.norm(world, axis=1, keepdims=True) * g.ball_r
        depth = np.where(in_groove(g, world), g.tread_depth, 0.0)
        centres = world - (world / g.ball_r) * (rp + depth)[:, None]
        local = (centres - dirs[i] * r_mid[i]) @ frames[i]
        pads.append(local)
        pad_r[i] = rp
    # painted dimples sit on the inner surface (rib tops in the band), radius r_in
    marker_local = np.stack([np.zeros(N), np.zeros(N), (g.r_in - r_mid) - 3e-4], 1)
    arp = 0.45 * sp
    a_world = anchor_dirs * g.ball_r
    a_depth = np.where(in_groove(g, a_world), g.tread_depth, 0.0)
    anchor_pads = anchor_dirs * (g.ball_r - arp - a_depth)[:, None]

    s = SkinModel(dirs=dirs, r_mid=r_mid, thickness=thickness, spacing=spacing,
                  region=region, frames=frames, anchor_dirs=anchor_dirs, anchor_r=anchor_r,
                  edges=edges, anchor_edges=aedges, faces=faces, ka=ka, kt=kt, kc=kc,
                  kc_anchor=kca, kmem=kmem, kmem_anchor=kmem_a, mass=mass,
                  armature=np.zeros(N), damping=np.zeros((N, 3)), pads=pads,
                  pad_radius=pad_r, anchor_pads=anchor_pads, anchor_pad_radius=arp,
                  marker_local=marker_local,
                  pocket_tris=band_tris if g.flex_pockets else np.zeros((0, 3), int))

    # --- stability: raise inertia (armature), then soften membrane --------
    # omega(mem, ms) = omega(mem, 1) / sqrt(ms), so only omega(mem, 1) is needed.
    dt, target = cfg.timestep, cfg.stability
    m_dof = np.repeat(mass, 3)

    def w_of(mem_):
        return _omega_max(_stiffness_matrix(s, mem_), m_dof)

    def ms_for(w_):
        return max(1.0, (w_ * dt / target) ** 2 * 1.02)

    ms_radial = ms_for(w_of(0.0))          # what the bending springs alone need
    if cfg.membrane_scale is not None:
        mem = cfg.membrane_scale
        ms = ms_for(w_of(mem))
    else:
        ms_full = ms_for(w_of(1.0))
        cap = max(cfg.max_mass_scale, ms_radial)
        if ms_full <= cap:
            mem, ms = 1.0, ms_full
        else:                               # soften the membrane just enough
            ms, lo, hi = cap, 0.0, 1.0
            for _ in range(14):
                mid = (lo + hi) / 2
                if ms_for(w_of(mid)) <= ms:
                    lo = mid
                else:
                    hi = mid
            mem = lo
    w = w_of(mem) / math.sqrt(ms)
    s.kmem = kmem * mem
    s.kmem_anchor = kmem_a * mem
    s.armature = mass * (ms - 1.0)
    Kd = _stiffness_matrix(s, 1.0).diagonal().reshape(N, 3)
    m_eff = (mass * ms)[:, None]
    s.damping = 2 * mat.damping_ratio * np.sqrt(Kd * m_eff)

    s.info = dict(
        n_nodes=N, n_band=int((region == 0).sum()), n_outer=int((region == 1).sum()),
        n_anchors=Na, n_pockets=int(len(band_tris)) if g.flex_pockets else 0, n_edges=len(edges), n_anchor_edges=len(aedges), n_faces=len(faces),
        lattice_edge=Lt, total_skin_mass=float(mass.sum()),
        k_point_band=float(k_pt[region == 0].mean()) if (region == 0).any() else None,
        k_point_outer=float(k_pt[region == 1].mean()) if (region == 1).any() else None,
        bending_length_band=float(ell[region == 0].mean()) if (region == 0).any() else None,
        mass_scale=ms, membrane_scale=mem, omega_max=w, omega_dt=w * dt, timestep=dt,
        material=mat.name, youngs=E, poisson=nu,
    )
    return s


def point_compliance(s: SkinModel) -> np.ndarray:
    """Radial point compliance (m/N) of each node in the built model; equals
    1/k_point by construction. Used by the tests."""
    N = s.n
    diag = s.ka.copy()
    np.add.at(diag, s.anchor_edges[:, 0], s.kc_anchor)
    np.add.at(diag, s.edges[:, 0], s.kc)
    np.add.at(diag, s.edges[:, 1], s.kc)
    K = np.diag(diag)
    for (i, j), k in zip(s.edges, s.kc):
        K[i, j] -= k; K[j, i] -= k
    return np.diag(np.linalg.inv(K))
