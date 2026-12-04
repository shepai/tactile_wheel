"""Still wide-angle camera at the ball centre.

MuJoCo cameras are pinhole cameras (fovy < 180 deg), so a 180-220 deg lens is
reproduced two ways:

* :func:`project_equidistant` projects 3D marker positions straight from the sim
  state (fast; what most tactile pipelines use);
* :class:`CubemapFisheye` renders five 90-degree cameras at the ball centre and
  remaps them into one equidistant fisheye image (r = f * theta).

Camera frame = the wheel module frame, OpenCV convention: +z looks out along the axle
(through the front cap), +x is image right, +y is image down. With the default module
orientation +y points at the ground, so the contact patch is at the bottom of the
image.
"""
from __future__ import annotations

import math

import numpy as np

# (look direction, up vector) for the cube faces, in the camera/module frame
CUBE_FACES = {
    "f": (np.array([0.0, 0.0, 1.0]), np.array([0.0, -1.0, 0.0])),
    "r": (np.array([1.0, 0.0, 0.0]), np.array([0.0, -1.0, 0.0])),
    "l": (np.array([-1.0, 0.0, 0.0]), np.array([0.0, -1.0, 0.0])),
    "d": (np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])),
    "u": (np.array([0.0, -1.0, 0.0]), np.array([0.0, 0.0, 1.0])),
}


def face_axes(look, up):
    """MuJoCo camera xyaxes (right, up) for a camera looking along ``look``."""
    right = np.cross(look, up)
    return right, up


def project_equidistant(P: np.ndarray, size: int = 480, fov_deg: float = 220.0):
    """Project camera-frame points (n,3) to fisheye pixels (n,2) with r = f*theta.
    Points outside the field of view are NaN."""
    P = np.asarray(P, float)
    f = (size / 2) / math.radians(fov_deg / 2)
    rxy = np.hypot(P[:, 0], P[:, 1])
    theta = np.arctan2(rxy, P[:, 2])
    phi = np.arctan2(P[:, 1], P[:, 0])
    r = f * theta
    uv = np.stack([size / 2 + r * np.cos(phi), size / 2 + r * np.sin(phi)], 1)
    uv[theta > math.radians(fov_deg / 2)] = np.nan
    return uv


def unproject_equidistant(uv: np.ndarray, size: int = 480, fov_deg: float = 220.0):
    """Unit ray directions for fisheye pixel coordinates (inverse of the above)."""
    f = (size / 2) / math.radians(fov_deg / 2)
    du, dv = uv[..., 0] - size / 2, uv[..., 1] - size / 2
    theta = np.hypot(du, dv) / f
    phi = np.arctan2(dv, du)
    return np.stack([np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), np.cos(theta)], -1), theta


class CubemapFisheye:
    """Precomputed remap from five 90 degree cube faces to an equidistant fisheye."""

    def __init__(self, face_px: int = 256, size: int = 480, fov_deg: float = 220.0):
        if fov_deg > 268:
            raise ValueError("five faces cover up to ~270 deg")
        self.face_px, self.size, self.fov = face_px, size, fov_deg
        v, u = np.mgrid[0:size, 0:size] + 0.5
        d, theta = unproject_equidistant(np.stack([u, v], -1), size, fov_deg)
        self.valid = theta <= math.radians(fov_deg / 2)
        names = list(CUBE_FACES)
        best = np.full(d.shape[:2], -np.inf)
        face = np.zeros(d.shape[:2], int)
        for k, n in enumerate(names):
            look, _ = CUBE_FACES[n]
            c = d @ look
            better = c > best
            best[better], face[better] = c[better], k
        col = np.zeros(d.shape[:2])
        row = np.zeros(d.shape[:2])
        for k, n in enumerate(names):
            look, up = CUBE_FACES[n]
            right, _ = face_axes(look, up)
            m = face == k
            dd = d[m]
            den = dd @ look
            px, py = (dd @ right) / den, (dd @ up) / den
            col[m] = (px + 1) / 2 * face_px - 0.5
            row[m] = (1 - py) / 2 * face_px - 0.5
        self.names = names
        self.face = face
        self.col = np.clip(col, 0, face_px - 1.001)
        self.row = np.clip(row, 0, face_px - 1.001)

    def remap(self, faces: dict) -> np.ndarray:
        """faces: name -> (face_px, face_px, C) image, row 0 at the top."""
        first = faces[self.names[0]]
        C = 1 if first.ndim == 2 else first.shape[2]
        stack = np.stack([faces[n].reshape(self.face_px, self.face_px, C) for n in self.names])
        r0, c0 = self.row.astype(int), self.col.astype(int)
        tr, tc = (self.row - r0)[..., None], (self.col - c0)[..., None]
        f = self.face
        out = ((1 - tr) * (1 - tc) * stack[f, r0, c0] + (1 - tr) * tc * stack[f, r0, c0 + 1]
               + tr * (1 - tc) * stack[f, r0 + 1, c0] + tr * tc * stack[f, r0 + 1, c0 + 1])
        out[~self.valid] = 0
        out = out.astype(first.dtype)
        return out[..., 0] if first.ndim == 2 else out


def marker_image(uv: np.ndarray, size: int = 480, radius: int = 3) -> np.ndarray:
    """Binary dot image from projected markers (cheap TacTip-style image)."""
    img = np.zeros((size, size), np.uint8)
    ok = np.isfinite(uv).all(1)
    yy, xx = np.mgrid[-radius:radius + 1, -radius:radius + 1]
    disk = (xx ** 2 + yy ** 2) <= radius ** 2
    for u, v in uv[ok].round().astype(int):
        r0, r1 = max(v - radius, 0), min(v + radius + 1, size)
        c0, c1 = max(u - radius, 0), min(u + radius + 1, size)
        if r0 < r1 and c0 < c1:
            img[r0:r1, c0:c1] |= disk[r0 - (v - radius):r1 - (v - radius),
                                      c0 - (u - radius):c1 - (u - radius)].astype(np.uint8) * 255
    return img


def render_interior(verts: np.ndarray, mesh, markers: np.ndarray, cfg, size: int = 480,
                    fov_deg: float | None = None, marker_d: float = 0.0025) -> np.ndarray:
    """Software fisheye render of the inside of the ball (no OpenGL needed).

    verts: deformed interior-mesh vertices in the camera frame (see
    interior.skin_vertices); markers: (N,3) marker centres in the camera frame.
    Shading is a headlight at the lens (ambient + Lambert), like MuJoCo's
    headlight, so pocket walls seen edge-on come out darker. Needs OpenCV."""
    import cv2

    fov_deg = fov_deg or cfg.fisheye_fov_deg
    uv = project_equidistant(verts, size, fov_deg)
    ok = np.isfinite(uv).all(1)
    img = np.zeros((size, size, 3), np.uint8)
    polys, cols, depth = [], [], []
    for faces, rgba in ((mesh.surface, cfg.inner_rgba), (mesh.pockets, cfg.pocket_rgba),
                        (mesh.caps, cfg.cap_rgba)):
        if not len(faces):
            continue
        F = faces[ok[faces].all(1)]
        a, b, c = verts[F[:, 0]], verts[F[:, 1]], verts[F[:, 2]]
        n = np.cross(b - a, c - a)
        cen = (a + b + c) / 3
        d = np.linalg.norm(cen, axis=1)
        cosv = (n * -cen).sum(1) / (np.linalg.norm(n, axis=1) * d + 1e-12)
        shade = 0.35 + 0.6 * np.clip(cosv, 0, 1)
        base = np.asarray(rgba[:3]) * 255 * 2.2           # dark TPU, brightened for display
        polys.append(uv[F]); depth.append(d)
        cols.append(np.clip(shade[:, None] * base, 0, 255))
    if polys:
        P, C, D = np.concatenate(polys), np.concatenate(cols), np.concatenate(depth)
        sh = 4
        for k in np.argsort(-D):
            cv2.fillConvexPoly(img, np.round(P[k] * (1 << sh)).astype(np.int32),
                               tuple(int(x) for x in C[k]), cv2.LINE_AA, sh)
    f = (size / 2) / math.radians(fov_deg / 2)
    muv = project_equidistant(markers, size, fov_deg)
    dist = np.linalg.norm(markers, axis=1)
    mc = tuple(int(255 * x) for x in cfg.marker_rgba[:3])
    for (u, v), dd in zip(muv, dist):
        if np.isfinite(u):
            r = max(1.0, f * (marker_d / 2) / dd)
            cv2.circle(img, (int(round(u * 16)), int(round(v * 16))), int(round(r * 16)), mc, -1,
                       cv2.LINE_AA, 4)
    return img
