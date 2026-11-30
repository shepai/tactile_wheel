// =====================================================================
//  TPU tread ball with painted markers  (OpenSCAD, units mm)
//
//  A 3D-printed TPU version of the silicone tread ball for
//  tactile_ball_drive.scad. It bolts straight onto the hub: a flange inside
//  the back has six nut pockets lined up with the hub's six M3 holes, so
//  the clamp segments aren't needed. Six M3x16 go in from behind the ring
//  gear lip, through the hub, into the nuts.
//
//  Flex band: round the middle (where it touches the ground) the inside
//  has a triangle pattern of shallow pockets. The thin triangle panels
//  give, the ribs between them act as hinges, so the ball deforms mostly
//  in the middle band. Markers sit on the rib crossings, which move the
//  most clearly as the panels flex.
//
//  Inside are marker points for the camera to track:
//    marker_style = "dimple"  small round pits. Brush paint over them and
//                             wipe the surface clean - paint stays in the
//                             pits, giving crisp dots. (default)
//    marker_style = "bump"    small domes to dab paint onto (TacTip style)
//  Paint white markers on black TPU (or the other way round).
//
//  Parts (set `part`, render F6, export STL - Manifold renderer strongly
//  recommended, CGAL is very slow with hundreds of markers):
//    tyre       print cut face down, no supports. TPU 95A or 85A.
//               Press an M3 nut into each of the six pockets on the
//               back flange before fitting.
//    front_cap  black PLA or TPU; snaps into the front opening to keep
//               light out. Print face down, no supports.
//    view / section   pictures only
//
//  Why it has a front opening: a closed sphere can't be printed without
//  supports inside, and supports can't be got out of a TPU ball. With the
//  ball cut at the back and open at the front, every surface is 45 degrees
//  or less. The front cap closes it again.
//
//  Print: 3-4 walls (the thin wall is then solid), 15% infill for the
//  thick back rim, slow (20-30 mm/s), retraction low or off for TPU.
// =====================================================================

/* [What to show] */
part = "view"; // [view, section, tyre, front_cap]

/* [Ball - must match tactile_ball_drive.scad] */
ball_r    = 75;   // outer radius
cut_d     = 50;   // flat back cut, this far behind the centre
band_wall = 10;   // back rim thickness = drive's `wall`, so the clamp fits
band_len  = 10;   // back rim length (drive grips the first 8 mm)

/* [Mounting - must match the drive's hub screws] */
flange_t    = 5;     // flange inside the back, sits on the hub floor
flange_ir   = 33;    // flange inner radius (clears the hub's bearing tube)
screw_count = 6;
screw_r     = 39.4;  // drive: ring_or + head_d / 2 + 0.75
screw_d     = 3.3;
nut_af      = 5.6;   // M3 nut across flats + clearance
nut_h       = 2.6;

/* [Flex band] */
flex      = true;
flex_band = 50;      // height of the triangle zone, centred on the middle
tri_side  = 12;      // triangle size (rounded so they wrap evenly)
rib_w     = 2;       // ribs between the triangles
membrane  = 0.9;     // thinnest TPU left, under a tread groove

/* [TPU shell] */
wall    = 3.5;    // thin wall everywhere else
front_d = 58;     // front opening face, this far in front of the centre

/* [Markers] */
marker_style   = "dimple"; // [dimple, bump]
marker_d       = 2.5;      // dot diameter
marker_depth   = 0.8;      // pit depth / bump height
marker_spacing = 7;        // centre-to-centre

/* [Tread] */
tread_depth   = 1.2;
tread_width   = 80;
tread_count   = 20;
groove_w      = 6;
chevron_angle = 30;

/* [Front cap] */
cap_t    = 2;     // cap plate thickness
plug_len = 2;     // how far the plug reaches into the opening
cap_snap = 0.2;   // plug oversize for a tight fit

/* [Quality] */
$fn = 96;

/* [Hidden] */
big    = 1000;
r_in   = ball_r - wall;
r_band = ball_r - band_wall;
h_b    = -cut_d + band_len;              // top of the thick back rim
// 45 degree roof near the front (rho + h <= K), meeting the inner sphere
// at the front face, so nothing inside overhangs more than 45 degrees
K      = front_d >= r_in / sqrt(2) ? front_d + sqrt(r_in * r_in - front_d * front_d) : big;
h_roof = front_d >= r_in / sqrt(2) ? (K - sqrt(2 * r_in * r_in - K * K)) / 2 : front_d;
rf     = K - front_d;                    // front opening radius
ro     = sqrt(ball_r * ball_r - front_d * front_d);   // outside radius at the front face
band_lat = min(85, (tread_width / 2) / ball_r * 180 / PI);

assert(rf < ro - 2, "front opening too big: increase wall or reduce front_d");
assert(tread_depth + (marker_style == "dimple" ? marker_depth : 0) < wall - 1,
       "tread + markers too deep for the wall");
assert(ball_r * sin(band_lat) < -h_b, "tread runs into the back rim");

// triangle lattice round the middle, in (arc length s, height h) on the
// inside surface; one edge family vertical, the others at 30 degrees, so
// pocket ceilings print without supports
hb     = flex ? flex_band / 2 : 0;
n_col  = 2 * round(2 * PI * r_in / (0.866 * tri_side) / 2);
dx     = 2 * PI * r_in / n_col;
Lt     = dx / 0.866;
n_row  = ceil(hb / Lt) + 1;
r_floor = ball_r - tread_depth - membrane;     // pocket floor
f_in   = (Lt / (2 * sqrt(3)) - rib_w / 2) / (Lt / (2 * sqrt(3)));   // pocket inset
function inband(t) = abs(t[0][1]) <= hb && abs(t[1][1]) <= hb && abs(t[2][1]) <= hb;
tris = flex ? [for (j = [0 : n_col - 1], i = [-n_row : n_row])
            let(s0 = j * dx, s1 = (j + 1) * dx, oL = (j % 2) / 2, oR = ((j + 1) % 2) / 2,
                t1 = [[s0, (i + oL) * Lt], [s0, (i + 1 + oL) * Lt], [s1, (i + oL + 0.5) * Lt]],
                t2 = [[s1, (i + oR) * Lt], [s1, (i + 1 + oR) * Lt], [s0, (i + oR + 0.5) * Lt]])
            each [t1, t2]] : [];
band_tris  = [for (t = tris) if (inband(t)) t];
band_nodes = flex ? [for (j = [0 : n_col - 1], i = [-n_row : n_row])
                let(h = (i + (j % 2) / 2) * Lt) if (abs(h) <= hb) [j * dx, h]] : [];
// (s, h) on the inside surface -> 3D point at radius R
function sp(q, R) = let(a = q[0] / r_in * 180 / PI, rr = sqrt(r_in * r_in - q[1] * q[1]))
                    R / r_in * [rr * cos(a), rr * sin(a), q[1]];

// markers: rib crossings in the flex band, Fibonacci points elsewhere
n_all  = round(4 * PI * r_in * r_in / (marker_spacing * marker_spacing * sqrt(3) / 2));
h_lo   = (h_b + marker_spacing / 2) / r_in;
h_hi   = (h_roof - marker_spacing / 2) / r_in;
rc     = marker_style == "dimple" ? r_in - marker_d / 2 + marker_depth
                                  : r_in + marker_d / 2 - marker_depth;
marker_pts = [for (i = [0 : n_all - 1])
                 let(hu = 1 - 2 * (i + 0.5) / n_all, s = sqrt(1 - hu * hu), a = i * 137.50776)
                 if (hu > h_lo && hu < h_hi && abs(hu * r_in) > hb + marker_spacing / 2)
                     rc * [s * cos(a), s * sin(a), hu]];
all_markers = concat(marker_pts, [for (q = band_nodes) sp(q, rc)]);

echo(str("Markers: ", len(all_markers), " (", len(band_nodes), " on the flex band). Triangles: ",
         len(band_tris), ", side ", Lt, " mm. Front opening ", 2 * rf, " mm across."));
assert(r_floor > r_in + 0.4, "flex pockets too shallow: reduce membrane or tread_depth");
assert(flange_ir < screw_r - nut_af, "flange too narrow for the nut pockets");

// ------------------------------------------------------------ shell ---

module half_plane_45() {                 // rho + h <= K
    translate([K / 2, K / 2]) rotate(45) translate([-big, -2 * big]) square([2 * big, 2 * big]);
}

module cavity_2d() {
    union() {
        circle(r = r_band);                              // thick back rim
        intersection() {
            circle(r = r_in);                            // thin wall
            translate([-big, h_b]) square([2 * big, big]);
            half_plane_45();                             // roof, so the front prints
        }
    }
}

module shell_2d() {
    intersection() {
        difference() {
            circle(r = ball_r);
            cavity_2d();
        }
        translate([0, -cut_d]) square([big, cut_d + front_d]);
    }
}

module tread_zone() {
    L = ball_r + 10;
    rotate_extrude()
        intersection() {
            difference() {
                circle(r = ball_r + 1);
                circle(r = ball_r - tread_depth);
            }
            polygon([[0, 0], [L, -L * tan(band_lat)], [L, L * tan(band_lat)]]);
        }
}
module chevron() {
    L = ball_r + 10;
    for (s = [1, -1])
        intersection() {
            rotate([s * chevron_angle, 0, 0]) cube([2 * L, groove_w, 2 * L], center = true);
            translate([0, -L, s > 0 ? -0.01 : -L]) cube([L, 2 * L, L + 0.01]);
        }
}
module grooves() {
    intersection() {
        tread_zone();
        union() for (i = [0 : tread_count - 1]) rotate([0, 0, i * 360 / tread_count]) chevron();
    }
}

module markers() {
    for (p = all_markers) translate(p) sphere(d = marker_d, $fn = 12);
}

module flex_pockets() {
    for (t = band_tris)
        let(c = (t[0] + t[1] + t[2]) / 3)
            hull() for (v = t, R = [r_in - 1, r_floor])
                translate(sp(c + (v - c) * f_in, R)) cube(0.01, center = true);
}

module mount_flange() {                  // sits on the hub floor; nuts in pockets on top
    rim_r = sqrt(r_band * r_band - pow(cut_d - flange_t, 2));   // back rim's inside edge at the flange top
    difference() {
        translate([0, 0, -cut_d]) difference() {
            cylinder(r = rim_r + 1, h = flange_t);
            translate([0, 0, -1]) cylinder(r = flange_ir, h = flange_t + 2);
        }
        for (i = [0 : screw_count - 1])
            rotate([0, 0, (i + 0.5) * 360 / screw_count]) translate([screw_r, 0, -cut_d]) {
                translate([0, 0, -1]) cylinder(d = screw_d, h = flange_t + 2);
                translate([0, 0, flange_t - nut_h - 0.4]) cylinder(d = nut_af / cos(30), h = nut_h + 1, $fn = 6);
            }
    }
}

module tyre() {                          // ball centre at the origin, cut at z = -cut_d
    difference() {
        union() {
            rotate_extrude($fn = 192) shell_2d();
            mount_flange();
            if (marker_style == "bump") markers();
        }
        if (tread_depth > 0) grooves();
        if (flex) flex_pockets();
        if (marker_style == "dimple") markers();
    }
}

module front_cap() {                     // in place on the ball
    translate([0, 0, front_d]) cylinder(r = ro - 0.5, h = cap_t);
    translate([0, 0, front_d - plug_len])            // plug follows the 45 degree opening
        difference() {
            cylinder(r1 = rf + plug_len + cap_snap, r2 = rf + cap_snap, h = plug_len + 0.01);
            translate([0, 0, -1]) cylinder(r = rf - 3, h = plug_len + 2);
        }
}

module cut() {
    intersection() {
        children();
        translate([-big, -big / 2, -big / 2]) cube(big);
    }
}

// ---------------------------------------------------------- output ---

if (part == "view") {
    color("DimGray") tyre();
    color("Black") front_cap();
} else if (part == "section") {
    color("DimGray") cut() tyre();
    color("Black") cut() front_cap();
} else if (part == "tyre") {
    translate([0, 0, cut_d]) tyre();
} else if (part == "front_cap") {
    rotate([180, 0, 0]) translate([0, 0, -(front_d + cap_t)]) front_cap();
}
