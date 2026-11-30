// =====================================================================
//  Rolling tactile ball: gear drive + still camera  (OpenSCAD, units mm)
//
//  The cut silicone tread ball spins on two bearings around a camera
//  post that never turns. An internal ring gear wrapped around the
//  gearbox's motor gears turns the ball.
//
//  Set `part`, render (F6), export STL. Printable parts come out in
//  print orientation and need no supports (camera_mount may need some at
//  in-between cam_tilt angles; 0 and 90 print clean).
//
//  Camera: by default it looks straight out along the axle from the
//  ball's centre, so a wide-angle lens sees the tread all the way round.
//  A 180 degree lens sees the front half of the tread band; ~220 degrees
//  sees all of it.
//
//  STILL - clamped to the gearbox's centre stud
//    axle_base     sits on a lock nut on the stud, just in front of the
//                  motor gears; carries the camera cable out between them
//    axle_tube     the bearings run on this
//    camera_mount  holds the front bearing on and carries the camera
//  TURNING
//    ring_gear     internal gear around the motor gears
//    hub           bearing housing + the cup the cut ball sits in
//    clamp_segment print 3. They go inside the ball; six screws pull them
//                  back and pinch the ball's cut edge into the cup
//  ring_test       4 mm slice of the ring gear: print this first and try
//                  it on the motor gears
//  assembly / exploded / section are views only
//
//  Buy: 2x 6807-2RS bearings (35x47x7), 6x M3x16 + 6 nuts, 3x M3x10,
//       4x M2x6 (camera), 2x M8 nuts + 1 washer
//
//  Assembly
//   1. Ring_gear onto the motor gears, flat lip forwards. (Nothing still
//      sits between the motor gears except the stud, and every still part
//      passes through the ring gear, so the order is flexible.)
//   2. Cable: out through a hole in the gearbox face (at cable_exit_r,
//      between motor gears), up through the exit hole in axle_base and
//      along its groove.
//   3. Run an M8 lock nut down the stud until it is 0.5 mm in front of
//      the motor gears. axle_base over it (nut in the pocket in
//      its back, groove forwards), axle_tube on top (pins in holes, cable
//      up its slot). Washer + M8 nut down the tube. Turn the pair so the
//      cable groove points between motor gears, then tighten with a
//      13 mm deep socket.
//   4. Press a bearing into each end of the hub, slide it onto the tube.
//   5. camera_mount onto the tube end (3x M3x10); this holds the hub on.
//      Screw the camera on (4x M2), plug in the cable.
//   6. Cut the ball flat, 25 mm in from the end with the old 15 mm hole.
//      Press a nut into each clamp segment pocket, feed the segments in
//      through the hole (nuts facing the ball's centre), press the ball
//      into the cup.
//   7. Six M3x16 from behind the ring gear lip, through the hub, into the
//      segment nuts. Tighten evenly until the ball's edge is squeezed.
// =====================================================================

/* [What to show] */
part = "ring_test"; // [assembly, exploded, section, ring_gear, hub, clamp_segment, axle_base, axle_tube, camera_mount, ring_test]
explode      = 35;
show_ball    = true;
show_gearbox = true;

/* [Gearbox - measure yours] */
pinion_tip_d  = 64;    // circle through the outer tips of the motor gears
gear_module   = 1;     // motor gear tip diameter / (teeth + 2)
pinion_teeth  = 20;    // teeth on one motor gear
pinion_angles = [135, 315]; // where the motor gears sit: 0 = right, 90 = up (camera looks down)
pinion_front  = 12;    // gearbox face to the front face of the motor gears
pinion_w      = 10;    // motor gear thickness (picture only)
gearbox_d     = 70;    // picture only
stud_d        = 8;     // centre stud thread (M8)
gear_gap      = 1;     // clearance between the motor gear fronts and the axle base

/* [Ring gear] */
ring_w         = 8;    // tooth width; ends flush with the motor gear fronts
ring_wall      = 3.5;  // plastic outside the tooth roots
backlash       = 0.15; // printing clearance on the teeth
pressure_angle = 20;

/* [Bearings - 2x 6807-2RS] */
brg_id   = 35;
brg_od   = 47;
brg_w    = 7;
bore_fit = 0.15;  // added to the hub's bearing bore
seat_fit = 0.1;   // taken off the axle's bearing seat

/* [Ball] */
ball_r         = 75;
wall           = 10;
cut_d          = 50;  // ball is cut flat this far from its centre (takes 25 mm off the end)
grip           = 6;   // how far the cup reaches up the outside of the ball
clamp_t        = 6;   // clamp segment thickness
clamp_gap      = 2;   // squeeze travel: segments start this far off the cup floor
clamp_segments = 3;
screw_count    = 6;   // M3x16 + nuts

/* [Tread - picture only] */
tread_depth   = 3;
tread_width   = 80;
tread_count   = 20;
groove_w      = 6;
chevron_angle = 30;

/* [Camera] */
cam_board    = [32, 32]; // board width, height
cam_holes    = [28, 28]; // mounting hole spacing
cam_hole_d   = 1.8;      // M2 screws cut their own thread
cam_board_t  = 1.6;
cam_standoff = 4;        // gap behind the board for its parts
cam_lens_d   = 16;
cam_lens_h   = 20;       // lens height above the board
cam_tilt     = 0;        // 0 = looks straight out along the axle, sees the tread all round; 90 = looks sideways
cam_pcb_z    = -20;      // board front face, from the ball centre along the view (-20 = lens tip at the centre)
cable_d      = 6;        // cable channel
cable_angle  = 90;       // where the cable leaves axle_base; aim between motor gears
cable_exit_r = 24;       // radius of the cable exit hole

/* [Quality] */
$fn = 96;

/* [Hidden] */
big = 1000;
m   = gear_module;

// ring gear
ring_teeth = round(pinion_tip_d / m - 2);
R       = ring_teeth * m / 2;      // pitch radius
r_tip   = R - m;                   // tooth tips (inside)
r_root  = R + 1.25 * m;            // tooth roots
ring_or = r_root + ring_wall;
rp      = pinion_teeth * m / 2;
cd      = R - rp;                  // motor gear centre distance
reach   = cd - rp - m;             // motor gear tips come this close to the axis
tau     = 360 / ring_teeth;

// hardware
screw_d  = 3.3;  head_d = 5.8;  nut_af = 5.6;  nut_h = 2.6;
m8_nut_h = 6.5;  m8_washer = 1.6;

// axial stack, z = 0 at the gearbox face
z_ring0  = pinion_front - ring_w;  // ring gear back
z_fl0    = pinion_front + gear_gap; // axle base: sits wholly in front of the motor gears
nut_pocket_r = 13 / cos(30) / 2 + 0.3;   // lock nut hides in a round pocket in its back
fl_t     = max(cable_d + 4, m8_nut_h + 3.5);
z_fl1    = z_fl0 + fl_t;
z_lip0   = z_fl1 + 1;              // ring gear lip
lip_t    = 3;
z_hub0   = z_lip0 + lip_t;         // hub back = rear bearing back
hub_t    = 4;
z_cut    = z_hub0 + hub_t;         // cup floor = ball cut plane
z_rid0   = z_hub0 + brg_w;
ridge_w  = 2;
z_rid1   = z_rid0 + ridge_w;
z_ax_end = z_rid1 + brg_w;         // front bearing front = axle end
cm_t     = 3;
z_C      = z_cut + cut_d;          // ball centre
r_in     = ball_r - wall;
z_cl0    = z_cut + clamp_gap;
z_cl1    = z_cl0 + clamp_t;

// radii
groove_r0   = nut_pocket_r + 1.2 + cable_d / 2;
fl_r        = r_tip - 1;            // passes through the ring gear's teeth
sh_r        = brg_id / 2 + 1.5;    // touches only the inner race
seat_r      = brg_id / 2 - seat_fit / 2;
ax_bore_r   = 10;                  // room for the M8 nut and a socket
slot_r1     = 15.5;
floor_t     = 3;
key_r       = 13;  key_d = 4;  key_h = 3;
cm_screw_r  = 14;
arm_r       = 9;
hub_bore_r  = brg_od / 2 + bore_fit / 2;
ridge_ir    = brg_od / 2 - 1.5;
hub_tube_or = hub_bore_r + 3;
screw_r     = ring_or + head_d / 2 + 0.75;
lip_ir      = fl_r + 1.5;           // and through its lip
lip_or      = screw_r + 4.5;
open_r      = sqrt(r_in * r_in - cut_d * cut_d);       // ball hole, inside edge
cup_or      = sqrt(ball_r * ball_r - pow(cut_d - grip, 2)) + 3;
clamp_ir    = screw_r - 6;
seg_gap     = 2;   // degrees between clamp segments
rib_count = 12;  rib_r0 = open_r + 2.5;  rib_r1 = open_r + 12.5;  rib_w = 1;  rib_h = 0.8;

// camera, in its own frame: board front face at z = 0, looking along +z
bw = cam_board[0];  bh = cam_board[1];
plate_t  = 3;
pcb_back = -cam_board_t;
pl_front = pcb_back - cam_standoff;
pl_back  = pl_front - plate_t;
side_arm = cam_tilt >= 45;          // sideways camera: arm to one edge; facing out: plate on a cone
root_len = side_arm ? 8 : 0;
y_root0  = side_arm ? -(bh / 2 + 1 + root_len) : -bh / 2;
y_root1  = -(bh / 2 + 1);

stud_min = z_fl1 + floor_t + m8_washer + m8_nut_h + 1;
stud_max = z_ax_end - 1;

function ang_dist(a, b) = abs(((a - b) % 360 + 540) % 360 - 180);
cable_clear = acos(max(-1, min(1, (pow(cable_exit_r, 2) + pow(cd, 2) - pow(rp + m + 1 + cable_d / 2, 2))
                          / (2 * cable_exit_r * cd))));

assert(abs(pinion_tip_d / m - 2 - ring_teeth) < 0.3,
       "pinion_tip_d and gear_module don't give a whole number of ring teeth - recheck the module");
assert(fl_r < r_tip - 0.5 && fl_r < lip_ir - 0.5, "axle base would not pass through the ring gear");
assert(z_ring0 >= 0.5, "ring_w is wider than the space in front of the gearbox face");
assert(min([for (p = pinion_angles) ang_dist(cable_angle, p)]) > cable_clear,
       "cable exit hits a motor gear: change cable_angle");
assert(screw_r + screw_d / 2 < open_r + 0.5, "ball hole too small for the clamp screws: reduce cut_d");
assert(screw_count % clamp_segments == 0, "screw_count must divide evenly between the clamp segments");

echo(str("Ring gear: ", ring_teeth, " teeth, module ", m,
         ". Motor gear centres must be ", cd, " mm from the stud."));
echo(str("Cut the stud so it sticks out ", stud_min, " to ", stud_max, " mm from the gearbox face."));
echo(str("Ball centre ", z_C, " mm in front of the gearbox face; front of the ball at ", z_C + ball_r, " mm."));

// ------------------------------------------------------------ gears ---

function inv(a) = tan(a) - a * PI / 180;                     // a in degrees
function rot2(p, a) = [p[0] * cos(a) - p[1] * sin(a), p[0] * sin(a) + p[1] * cos(a)];
// half the angular width of a tooth at radius r, degrees
function half_ang(r, rb, psi, pa) =
    max(0, psi + inv(pa) - inv(acos(min(1, rb / max(r, rb))))) * 180 / PI;
// involute gear outline; bl = backlash taken off each tooth (negative widens)
function gear_pts(z, mm, pa, add, ded, bl, n = 6) =
    let(rpp = z * mm / 2, rb = rpp * cos(pa), psi = PI / (2 * z) - bl / (2 * rpp),
        r0 = rpp - ded, r1 = rpp + add,
        rs = [for (i = [0 : n]) r0 + (r1 - r0) * i / n])
    [for (k = [0 : z - 1])
        for (p = concat(
                [for (r = rs) let(a = half_ang(r, rb, psi, pa)) [r * cos(-a), r * sin(-a)]],
                [for (i = [n : -1 : 0]) let(r = rs[i], a = half_ang(r, rb, psi, pa)) [r * cos(a), r * sin(a)]]))
            rot2(p, k * 360 / z)];

// where the gears line up in the pictures
ring_phase = pinion_angles[0] - round(pinion_angles[0] / tau) * tau;
function pinion_phase(p) =
    let(pk = ring_phase + round((p - ring_phase) / tau) * tau) p + (R / rp) * (pk - p);

module ring_2d() {
    difference() {
        circle(r = ring_or);
        polygon(gear_pts(ring_teeth, m, pressure_angle, 1.25 * m, m, -backlash));
    }
}

module tube(ri, ro, h) {
    difference() {
        cylinder(r = ro, h = h);
        translate([0, 0, -1]) cylinder(r = ri, h = h + 2);
    }
}

module screw_holes() {
    for (i = [0 : screw_count - 1])
        rotate([0, 0, (i + 0.5) * 360 / screw_count])
            translate([screw_r, 0, -big / 2]) cylinder(d = screw_d, h = big);
}

// ------------------------------------------------------- turning ---

module ring_gear() {
    difference() {
        union() {
            difference() {
                translate([0, 0, z_ring0]) cylinder(r = ring_or, h = z_lip0 - z_ring0 + 0.01);
                translate([0, 0, z_ring0 - 1]) linear_extrude(height = pinion_front - z_ring0 + 1)
                    polygon(gear_pts(ring_teeth, m, pressure_angle, 1.25 * m, m, -backlash));
                translate([0, 0, pinion_front - 0.01]) cylinder(r = r_root + 0.3, h = big);
            }
            translate([0, 0, z_lip0]) tube(lip_ir, lip_or, lip_t);
        }
        screw_holes();
    }
}

module cup_profile() {
    polygon(concat(
        [for (i = [0 : 12]) let(z = z_cut + grip * i / 12)
            [sqrt(ball_r * ball_r - pow(z_C - z, 2)), z]],
        [[cup_or, z_cut + grip], [cup_or, z_cut - 0.01]]));
}

module hub() {
    difference() {
        union() {
            translate([0, 0, z_hub0]) cylinder(r = cup_or, h = hub_t);
            translate([0, 0, z_hub0]) cylinder(r = hub_tube_or, h = z_ax_end - z_hub0);
            rotate_extrude() cup_profile();
            // ribs bite into the ball's cut face so it can't slip
            for (i = [0 : rib_count - 1])
                rotate([0, 0, (i + 0.5) * 360 / rib_count])
                    translate([rib_r0, -rib_w / 2, z_cut - 0.01])
                        cube([rib_r1 - rib_r0, rib_w, rib_h + 0.01]);
        }
        // bearing bore with a ridge between the two bearings
        translate([0, 0, z_hub0 - 1]) cylinder(r = hub_bore_r, h = z_rid0 - z_hub0 + 1);
        translate([0, 0, z_rid0 - 0.01]) cylinder(r = ridge_ir, h = ridge_w + 0.02);
        translate([0, 0, z_rid1]) cylinder(r = hub_bore_r, h = big);
        screw_holes();
    }
}

module clamp_profile() {
    polygon(concat(
        [[clamp_ir, z_cl0]],
        [for (i = [0 : 12]) let(z = z_cl0 + clamp_t * i / 12)
            [sqrt(r_in * r_in - pow(z_C - z, 2)), z]],
        [[clamp_ir, z_cl1]]));
}

module clamp_segment(k = 0) {
    span = 360 / clamp_segments;
    spc  = screw_count / clamp_segments;
    rotate([0, 0, span * (k + 0.5)])
        difference() {
            rotate([0, 0, -(span - seg_gap) / 2])
                rotate_extrude(angle = span - seg_gap) clamp_profile();
            for (j = [0 : spc - 1])
                rotate([0, 0, (j - (spc - 1) / 2) * 360 / screw_count])
                    translate([screw_r, 0, 0]) {
                        translate([0, 0, z_cl0 - 1]) cylinder(d = screw_d, h = clamp_t + 2);
                        translate([0, 0, z_cl1 - nut_h - 0.4])
                            cylinder(d = nut_af / cos(30), h = nut_h + 1, $fn = 6);
                    }
        }
}

// --------------------------------------------------------- still ---

module axle_base() {
    difference() {
        union() {
            translate([0, 0, z_fl0]) cylinder(r = fl_r, h = fl_t);
        }
        translate([0, 0, -1]) cylinder(d = stud_d + 0.4, h = big);
        translate([0, 0, z_fl0 - 1]) cylinder(r = nut_pocket_r, h = m8_nut_h + 0.5);   // lock nut pocket: base rests on the nut
        rotate([0, 0, cable_angle]) {
            hull() {                                   // cable groove
                translate([groove_r0, 0, z_fl1 - cable_d]) cylinder(d = cable_d, h = cable_d + 1);
                translate([cable_exit_r, 0, z_fl1 - cable_d]) cylinder(d = cable_d, h = cable_d + 1);
            }
            translate([cable_exit_r, 0, z_fl0 - 1]) cylinder(d = cable_d, h = fl_t + 2);
        }
        for (s = [-1, 1])                              // key holes
            rotate([0, 0, cable_angle + 90 * s])
                translate([key_r, 0, z_fl1 - key_h - 0.5]) cylinder(d = key_d + 0.4, h = key_h + 1);
    }
}

module axle_tube() {
    difference() {
        union() {
            translate([0, 0, z_fl1]) cylinder(r = sh_r, h = z_hub0 - z_fl1 + 0.01);
            translate([0, 0, z_hub0]) cylinder(r = seat_r, h = z_ax_end - z_hub0);
            for (s = [-1, 1])                          // key pins
                rotate([0, 0, cable_angle + 90 * s])
                    translate([key_r, 0, z_fl1 - key_h]) cylinder(d = key_d, h = key_h + 0.01);
        }
        translate([0, 0, -1]) cylinder(d = stud_d + 0.4, h = big);
        translate([0, 0, z_fl1 + floor_t]) cylinder(r = ax_bore_r, h = big);
        rotate([0, 0, cable_angle]) hull() {           // cable slot
            translate([ax_bore_r, 0, z_fl1 - 1]) cylinder(d = cable_d, h = big);
            translate([slot_r1 - cable_d / 2, 0, z_fl1 - 1]) cylinder(d = cable_d, h = big);
        }
        for (a = [90, 180, 270])                       // camera_mount screws
            rotate([0, 0, cable_angle + a])
                translate([cm_screw_r, 0, z_ax_end - 10]) cylinder(d = 2.8, h = 11);
    }
}

module cam_place() {
    translate([0, 0, z_C]) rotate([cam_tilt, 0, 0]) translate([0, 0, cam_pcb_z]) children();
}
module cam_root() {
    translate([-arm_r, y_root0, pl_back]) cube([2 * arm_r, root_len, pcb_back - pl_back]);
}
module cam_plate() {
    c = side_arm ? max(0, bw / 2 - arm_r) : 0;         // 45 degree corners: no supports
    translate([0, 0, pl_back]) linear_extrude(height = plate_t)
        polygon([[-arm_r, y_root0], [arm_r, y_root0], [bw / 2, y_root0 + c],
                 [bw / 2, bh / 2], [-bw / 2, bh / 2], [-bw / 2, y_root0 + c]]);
}
module cam_bosses() {
    for (sx = [-1, 1], sy = [-1, 1])
        translate([sx * cam_holes[0] / 2, sy * cam_holes[1] / 2, pl_front - 0.01])
            cylinder(d = 5, h = cam_standoff + 0.01);
}
module cam_drill() {
    for (sx = [-1, 1], sy = [-1, 1])
        translate([sx * cam_holes[0] / 2, sy * cam_holes[1] / 2, pl_back - 1])
            cylinder(d = cam_hole_d, h = plate_t + cam_standoff + 2);
    translate([0, -bh / 2 + 8, pl_back - 1]) cylinder(d = 8, h = plate_t + 2);   // cable through
}
module cam_keepout() {
    translate([-bw / 2 - 0.5, -bh / 2 - 0.5, pl_front]) cube([bw + 1, bh + 1, big]);
}

module camera_mount() {
    difference() {
        union() {
            translate([0, 0, z_ax_end]) cylinder(r = sh_r, h = cm_t);
            difference() {
                hull() {
                    translate([0, 0, z_ax_end + cm_t - 0.01]) cylinder(r = side_arm ? arm_r : sh_r, h = 1);
                    if (side_arm) cam_place() cam_root();
                    else cam_place() cam_plate();
                }
                cam_place() cam_keepout();
            }
            cam_place() cam_plate();
            cam_place() cam_bosses();
        }
        cam_place() cam_drill();
        // flange screws, with hex-key access holes up through everything above
        for (a = [90, 180, 270])
            rotate([0, 0, cable_angle + a]) translate([cm_screw_r, 0, z_ax_end - 1]) {
                cylinder(d = screw_d, h = cm_t + 2);
                translate([0, 0, cm_t + 1]) cylinder(d = 6.5, h = big);
            }
        // cable comes up from the axle and out into the gap behind the board
        rotate([0, 0, cable_angle]) translate([12, 0, z_ax_end - 1]) cylinder(d = cable_d, h = big);
    }
}

// ------------------------------------------------- picture extras ---

module camera() {
    cam_place() {
        color("ForestGreen") translate([-bw / 2, -bh / 2, -cam_board_t]) cube([bw, bh, cam_board_t]);
        color("Black") cylinder(d = cam_lens_d, h = cam_lens_h);
    }
}

module bearings() {
    color("Silver") for (z = [z_hub0, z_rid1]) translate([0, 0, z]) tube(brg_id / 2, brg_od / 2, brg_w);
}

band_lat = min(85, (tread_width / 2) / ball_r * 180 / PI);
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
module cut_ball() {
    translate([0, 0, z_C])
        intersection() {
            difference() {
                sphere(r = ball_r);
                if (tread_depth > 0)
                    intersection() {
                        tread_zone();
                        union() for (i = [0 : tread_count - 1])
                            rotate([0, 0, i * 360 / tread_count]) chevron();
                    }
                sphere(r = r_in);
            }
            translate([-big / 2, -big / 2, -cut_d]) cube(big);
        }
}

module gearbox() {
    color("Silver") translate([0, 0, -4]) cylinder(d = gearbox_d, h = 4);
    color("Gainsboro") translate([0, 0, -64]) tube(gearbox_d / 2 - 2, gearbox_d / 2 + 2, 58);
    color("DimGray")
        for (p = pinion_angles)
            rotate([0, 0, p]) translate([cd, 0, pinion_front - pinion_w])
                rotate([0, 0, pinion_phase(p) - p]) linear_extrude(height = pinion_w)
                    polygon(gear_pts(pinion_teeth, m, pressure_angle, m, 1.25 * m, 0));
    color("LightGray") {
        cylinder(d = stud_d, h = (stud_min + stud_max) / 2);
        translate([0, 0, z_fl0 - 0.5]) cylinder(d = 13 / cos(30), h = m8_nut_h, $fn = 6);
    }
}

module turning() {
    rotate([0, 0, ring_phase]) {
        color("SteelBlue") ring_gear();
        color("LightSteelBlue") hub();
        color("RoyalBlue") for (k = [0 : clamp_segments - 1]) clamp_segment(k);
    }
}
module still() {
    color("Orange") axle_base();
    color("DarkOrange") axle_tube();
    color("Gold") camera_mount();
    camera();
}

module cut() {                                   // keep x <= 0
    intersection() {
        children();
        translate([-big, -big / 2, -big / 2]) cube(big);
    }
}

// ---------------------------------------------------------- output ---

if (part == "assembly") {
    if (show_gearbox) gearbox();
    still();
    turning();
    bearings();
    if (show_ball) color("Teal", 0.4) rotate([0, 0, ring_phase]) cut_ball();
} else if (part == "exploded") {
    e = explode;
    if (show_gearbox) gearbox();
    color("Orange") axle_base();
    color("DarkOrange") translate([0, 0, e]) axle_tube();
    color("SteelBlue") translate([0, 0, 2 * e]) rotate([0, 0, ring_phase]) ring_gear();
    translate([0, 0, 3 * e]) {
        color("LightSteelBlue") rotate([0, 0, ring_phase]) hub();
        bearings();
    }
    translate([0, 0, 4 * e]) {
        color("Gold") camera_mount();
        camera();
    }
    color("RoyalBlue") translate([0, 0, 5 * e]) rotate([0, 0, ring_phase])
        for (k = [0 : clamp_segments - 1]) clamp_segment(k);
    if (show_ball) color("Teal") translate([0, 0, 6 * e]) rotate([0, 0, ring_phase]) cut_ball();
} else if (part == "section") {
    if (show_gearbox) cut() gearbox();
    cut() still();
    cut() turning();
    cut() bearings();
    if (show_ball) color("Teal") cut() rotate([0, 0, ring_phase]) cut_ball();
} else if (part == "ring_gear") {
    rotate([180, 0, 0]) translate([0, 0, -z_hub0]) ring_gear();
} else if (part == "hub") {
    translate([0, 0, -z_hub0]) hub();
} else if (part == "clamp_segment") {
    translate([0, 0, -z_cl0]) clamp_segment(0);
} else if (part == "axle_base") {
    rotate([180, 0, 0]) translate([0, 0, -z_fl1]) axle_base();
} else if (part == "axle_tube") {
    rotate([180, 0, 0]) translate([0, 0, -z_ax_end]) axle_tube();
} else if (part == "camera_mount") {
    translate([0, 0, -z_ax_end]) camera_mount();
} else if (part == "ring_test") {
    linear_extrude(height = 4) ring_2d();
}
