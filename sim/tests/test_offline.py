"""Tests that need only NumPy/SciPy (no MuJoCo)."""
import math
import os
import xml.etree.ElementTree as ET
from collections import Counter

import numpy as np
import pytest

from tactile_wheel_sim.builder import ORIENT_LEFT, ORIENT_RIGHT, rig_xml, rover_xml
from tactile_wheel_sim.fisheye import (CUBE_FACES, CubemapFisheye, face_axes,
                                       project_equidistant, unproject_equidistant)
from tactile_wheel_sim.materials import MATERIALS, WheelConfig, reissner_point_stiffness
from tactile_wheel_sim.skin import build_skin, in_groove, point_compliance
from tactile_wheel_sim.terrains import TERRAIN_NAMES, make_terrain
from tactile_wheel_sim.textures import (BLOCK_HEIGHT, N_TEXTURES, heightmap_from_stl,
                                        texture_height_mm, texture_heightmap)

TEXTURES_REPO = os.environ.get("TEXTURES_REPO", os.path.join(os.path.dirname(__file__), "..", "..", "..", "3D-textures"))


@pytest.fixture(scope="module")
def tpu():
    return build_skin(WheelConfig())


def test_marker_layout_matches_scad(tpu):
    # tpu_tread_ball.scad: ~200 rib-crossing markers in the band, ~190 elsewhere
    assert tpu.info["n_band"] == 198
    assert 170 <= tpu.info["n_outer"] <= 210
    assert np.allclose(np.linalg.norm(tpu.dirs, axis=1), 1)


def test_point_stiffness_matches_reissner(tpu):
    mat = MATERIALS["tpu_95a"]
    c = point_compliance(tpu)
    k_expected = np.array([reissner_point_stiffness(mat.youngs, mat.poisson, t, r)
                           for t, r in zip(tpu.thickness, tpu.r_mid)])
    assert np.allclose(1 / c, k_expected, rtol=0.01)


@pytest.mark.parametrize("material,geometry", [("tpu_95a", "tpu"), ("ecoflex_00_30", "tpu"),
                                               ("dragonskin_30", "silicone_cast")])
def test_stable_at_timestep(material, geometry):
    s = build_skin(WheelConfig.make(material, geometry))
    assert s.info["omega_dt"] <= 1.02
    assert np.all(s.damping > 0) and np.all(s.ka > 0) and np.all(s.kc >= 0)


def test_tread_grooves_cover_plausible_area():
    g = WheelConfig().geometry
    rng = np.random.default_rng(0)
    th = rng.uniform(0, 2 * np.pi, 20000)
    z = rng.uniform(-0.035, 0.035, 20000)
    rho = np.sqrt(g.ball_r ** 2 - z ** 2)
    p = np.stack([rho * np.cos(th), rho * np.sin(th), z], 1)
    frac = in_groove(g, p).mean()
    # 20 grooves x 6 mm over a ~471 mm circumference, widened by the chevron angle
    assert 0.15 < frac < 0.45


def test_pads_inside_ball(tpu):
    g = WheelConfig().geometry
    P = tpu.node_positions()
    for i in range(tpu.n):
        c = P[i] + tpu.pads[i] @ tpu.frames[i].T
        r = np.linalg.norm(c, axis=1) + tpu.pad_radius[i]
        assert np.all(r <= g.ball_r + 1e-6)
        assert np.all(r >= g.ball_r - g.tread_depth - 1e-3)


def test_textures_peak_at_block_height():
    for tid in range(N_TEXTURES):
        H, xs, ys = texture_heightmap(tid, (0.04, 0.04), 2.5e-4)
        assert H.max() <= BLOCK_HEIGHT + 1e-6
        assert H.max() > BLOCK_HEIGHT - 2e-4


@pytest.mark.skipif(not os.path.isdir(os.path.join(TEXTURES_REPO, "Generator", "objects")),
                    reason="set TEXTURES_REPO to a clone of shepai/3D-textures")
def test_textures_match_printed_stls():
    objs = os.path.join(TEXTURES_REPO, "Generator", "objects")
    for i in range(N_TEXTURES):
        path = os.path.join(objs, f"z{i}_surface.stl")
        if not os.path.exists(path):
            continue
        H, xs, ys = heightmap_from_stl(path, res=5e-4)
        X, Y = np.meshgrid((xs - xs[0]) * 1e3, (ys - ys[0]) * 1e3)
        z = texture_height_mm(i, X, Y) * 1e-3
        d = H - z
        assert np.abs(d - np.median(d)).max() < 1e-5, i


def test_fisheye_roundtrip_and_cubemap():
    P = np.random.default_rng(1).normal(size=(200, 3))
    uv = project_equidistant(P, 300, 220)
    ok = np.isfinite(uv).all(1)
    d, _ = unproject_equidistant(uv[ok], 300, 220)
    assert np.allclose(d, P[ok] / np.linalg.norm(P[ok], axis=1, keepdims=True), atol=1e-9)
    S = 96
    cm = CubemapFisheye(S, 200, 220)
    faces = {}
    for n, (look, up) in CUBE_FACES.items():
        right, _ = face_axes(look, up)
        r, c = np.mgrid[0:S, 0:S] + 0.5
        dd = look + (2 * c / S - 1)[..., None] * right + (1 - 2 * r / S)[..., None] * up
        faces[n] = dd / np.linalg.norm(dd, axis=-1, keepdims=True)
    img = cm.remap(faces)
    v, u = np.mgrid[0:200, 0:200] + 0.5
    d, _ = unproject_equidistant(np.stack([u, v], -1), 200, 220)
    cosang = (img * d).sum(-1) / np.linalg.norm(img, axis=-1).clip(1e-9)
    assert np.degrees(np.arccos(np.clip(cosang[cm.valid], -1, 1))).mean() < 0.05


def test_orientations_right_handed():
    for M in (ORIENT_LEFT, ORIENT_RIGHT):
        assert np.isclose(np.linalg.det(M), 1)
        assert np.allclose(M[:, 1], [0, 0, -1])      # image down = world down


@pytest.mark.parametrize("name", TERRAIN_NAMES + ["mixed"])
def test_terrains(name):
    t = make_terrain(name, size=(2.0, 1.0), res=0.01, seed=0)
    assert t.heights.shape == (101, 201)
    assert np.isfinite(t.heights).all()
    assert np.ptp(t.heights) < 0.3


def test_xml_wellformed_unique_names(tpu):
    for sx in (rig_xml(WheelConfig(), tpu),
               rover_xml(WheelConfig(pad_spheres=1), build_skin(WheelConfig(pad_spheres=1)))):
        root = ET.fromstring(sx.xml)
        for tag in ("body", "joint", "site", "geom", "camera", "fixed", "spatial", "touch"):
            names = [e.get("name") for e in root.iter(tag) if e.get("name")
                     and not (tag == "joint" and e.get("joint"))]
            dup = [n for n, c in Counter(names).items() if c > 1]
            assert not dup, (tag, dup[:5])
        sites = {e.get("name") for e in root.iter("site")}
        for sp in root.iter("spatial"):
            for s in sp.iter("site"):
                assert s.get("site") in sites
        skins = root.findall("deformable/skin")
        assert {sk.get("name").split("_", 1)[1] for sk in skins} >= {"skin_inner", "skin_cap"}
        for sk in skins:
            nv = len(sk.get("vertex").split()) // 3
            f = np.array(sk.get("face").split(), int)
            assert f.max() < nv
            wsum = np.zeros(nv)
            for b in sk.iter("bone"):
                ids = np.array(b.get("vertid").split(), int)
                ws = np.array(b.get("vertweight").split(), float)
                np.add.at(wsum, ids, ws)
            assert np.allclose(wsum, 1, atol=1e-4)


def test_interior_pockets_match_scad(tpu):
    from tactile_wheel_sim.interior import build_interior, skin_vertices
    assert tpu.info["n_pockets"] == 308                    # "~300 triangular pockets"
    hull = {tuple(sorted(f)) for f in tpu.faces}
    assert all(tuple(sorted(t)) in hull for t in tpu.pocket_tris)
    g = WheelConfig().geometry
    m = build_interior(g, tpu)
    assert len(m.pocket_mouth) == 308
    r = np.linalg.norm(m.verts, axis=1)
    floors = m.pockets[6::7].ravel()                        # every 7th face is a floor
    assert np.allclose(r[floors], g.ball_r - g.band_thickness)
    assert np.allclose(m.weights.sum(1), 1)
    # skinning: rest pose and a rigid rotation reproduce the mesh exactly
    P = tpu.node_positions()
    assert np.allclose(skin_vertices(m, tpu, P, tpu.frames, np.zeros(3), np.eye(3)), m.verts)
    th = 0.9
    R = np.array([[np.cos(th), -np.sin(th), 0], [np.sin(th), np.cos(th), 0], [0, 0, 1]])
    out = skin_vertices(m, tpu, P @ R.T, np.einsum("ij,njk->nik", R, tpu.frames), np.zeros(3), R)
    assert np.allclose(out, m.verts @ R.T)
    # every visible face points at the camera (except pocket walls)
    V = m.verts
    for F in (m.surface, m.caps, m.pockets[6::7]):
        n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
        assert np.all((n * -V[F].mean(1)).sum(1) > 0)


def test_markers_on_rib_tops(tpu):
    g = WheelConfig().geometry
    r = np.linalg.norm(tpu.marker_positions(), axis=1)
    assert np.allclose(r, g.r_in - 3e-4)


def test_silicone_has_smooth_interior():
    from tactile_wheel_sim.interior import build_interior
    cfg = WheelConfig.make("dragonskin_10", "silicone_cast")
    m = build_interior(cfg.geometry, build_skin(cfg))
    assert len(m.pockets) == 0 and len(m.surface) > 0


def test_software_interior_render(tpu):
    cv2 = pytest.importorskip("cv2")
    from tactile_wheel_sim.fisheye import render_interior
    from tactile_wheel_sim.interior import build_interior, skin_vertices
    cfg = WheelConfig()
    m = build_interior(cfg.geometry, tpu)
    V = skin_vertices(m, tpu, tpu.node_positions(), tpu.frames, np.zeros(3), np.eye(3))
    img = render_interior(V, m, tpu.marker_positions(), cfg, 240)
    assert img.shape == (240, 240, 3)
    assert img.max() == 255 and 0 < img.mean() < 128


def test_tyre_and_drive_visuals(tpu):
    from tactile_wheel_sim.visuals import build_tyre, part_mesh, DRIVE_PARTS
    g = WheelConfig().geometry
    t = build_tyre(g, tpu, n_az=120)
    assert np.allclose(t.weights.sum(1), 1)
    r = np.linalg.norm(t.verts, axis=1)
    side = np.abs(t.verts[:, 2]) < g.front_d - 1e-4
    assert r[side].max() <= g.ball_r + 1e-9
    assert r[side].min() < g.ball_r - 0.8 * g.tread_depth        # grooves are cut
    # drive parts sit where tactile_ball_drive.scad assembles them (module frame)
    z = {n: part_mesh(n)[..., 2] for n, *_ in DRIVE_PARTS}
    assert np.isclose(z["hub"].min(), 0.027 - 0.081, atol=1e-4)            # hub back at z_hub0
    assert np.isclose(z["ring_gear"].max(), 0.027 - 0.081, atol=1e-4)      # lip meets the hub
    assert np.isclose(z["axle_tube"].max(), 0.043 - 0.081, atol=1e-4)      # axle end


def test_preview_renders(tpu):
    from tactile_wheel_sim.preview import render_cutaway
    img = render_cutaway(WheelConfig(), tpu, size=(160, 180), supersample=1)
    assert img.shape == (180, 160, 3) and img.min() < 60 and img.max() == 255
