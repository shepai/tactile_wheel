# Tactile Tread Ball

A soft silicone ball with a tyre-tread surface that spins around a camera that stays still. A motor gearbox turns the ball through an internal ring gear. Inside, a wide-angle camera sits at the ball's centre, looking out along the axle, and sees the inside of the silicone skin all the way round.

The project has three parts, both parametric OpenSCAD:

| File | What it makes |
|---|---|
| `tread_ball_mold.scad` | 3D-printed mold for casting the hollow silicone tread ball |
| `tactile_ball_drive.scad` | Drive and camera mechanism that bolts onto the gearbox and holds the ball |
| `tpu_tread_ball.scad` | Printed TPU ball that bolts onto the same drive, with a triangle flex band and marker dots inside |

![Assembled](images/drive_assembled.png)

---

## 1. The ball

| | Default |
|---|---|
| Outer radius | 75 mm (Ø150) |
| Wall thickness | 10 mm |
| Tread | 20 chevrons, 6 mm wide, 3 mm deep, in an 80 mm band around the equator |
| Opening (as cast) | Ø15 mm |
| Opening (after cutting) | cut flat 25 mm in from the end with the hole, giving an Ø83 mm opening |

All of these are parameters in the Customizer.

### Silicone needed

The ball is about 590 ml of silicone. Mix **about 700 g in total**, which allows for filling the funnels and what's left in the cup. For a 1:1 kit (Ecoflex, Dragon Skin) that's 350 g of A and 350 g of B. Use a slow-cure grade with 20+ min pot life, and degas before pouring.

---

## 2. The mold (`tread_ball_mold.scad`)

![Mold](images/mold_preview.png)

| Part | Material | Notes |
|---|---|---|
| `mold_bottom` | PLA / PETG | One seamless bowl on a flat base, ~320 g |
| `mold_top` | PLA / PETG | Lid with two pour funnels, core seat and tongue seal, ~320 g |
| `core` | **PVA** | Hollow shell that forms the inside of the ball, dissolves out afterwards, ~170 g |
| `clip` | PLA | Holds the core in place while pouring |

**How the mold tackles the usual problems**

- **Leaks:** it splits at the equator, so the lower half that holds most of the silicone has no seams. The joint has a tongue-and-groove seal clamped by 8× M5 bolts.
- **Silicone thickening before it fills:** there's no long sprue. Two short, wide funnels feed straight into the 10 mm gap, which fills from the bottom up.
- **Trapped air:** vents through the core's stalk let air out from around the opening, the only high point. The tread grooves have sloped ends, so there are no ledges for bubbles to hide under.
- **Getting the ball out:** the Ø15 opening is too small to pull out a solid core, so the core is PVA. It's modelled hollow, with a 3 mm shell, a central pillar and a pointed 45° roof, so it prints without supports inside and dissolves quickly from the inside.

**Print settings**
- Mold halves: 4 walls, 5 top/bottom layers, 15% infill. The walls stop silicone seeping through.
- Core: PVA, 3 walls, 15% infill, tree supports set to "build plate only".

**Hardware:** 8× M5×30 bolts and nuts.

**Casting**
1. Wipe mold release (or a thin film of petroleum jelly) on the cavity and the flange faces.
2. Push the core's neck up through the lid from below and slide the clip into the neck groove.
3. Lower the lid onto the bowl, tongue into the groove, and bolt it up.
4. Pour in a thin stream into **one** funnel; the other lets the air out. Keep going until both funnels are full.
5. After curing, remove the clip, unbolt, lever the lid off at the pry slots, and lift the ball out with the core still inside.
6. Cut the neck off flush and pull out the vent string. Poke a skewer down the hole to open the water channel, then soak in warm water, changing it now and then, until the PVA is gone.

---

## 3. The drive and camera mechanism (`tactile_ball_drive.scad`)

![Cut in half](images/drive_section.png)

### How it works
- **Stays still:** an axle clamps onto the gearbox's M8 centre stud and carries the camera at the ball's centre. The camera cable runs down inside the axle and out between the motor gears.
- **Turns:** an internal **ring gear** (62 teeth, module 1) wraps around the gearbox's two motor gears, whose tips sit on a Ø64 mm circle. It's screwed to a **hub** that runs on two bearings on the still axle.
- **Holding the ball:** the cut ball sits in a cup on the hub. Three **clamp segments** go inside the ball, and six screws pull them back to pinch the ball's cut edge into the cup. Nothing goes through the silicone, and small ribs in the cup stop it slipping.

![Ring gear around the motor gears](images/drive_gears.png)

### Parts

| Part | Stays still / turns | Notes |
|---|---|---|
| `axle_base` | still | Sits in front of the motor gears on a lock nut (hidden in a pocket), carries the cable groove |
| `axle_tube` | still | The bearings run on it |
| `camera_mount` | still | Holds the front bearing in place and carries the camera board |
| `ring_gear` | turns | Internal gear around the motor gears |
| `hub` | turns | Bearing housing plus the cup for the ball |
| `clamp_segment` | turns | Print 3 |
| `ring_test` | — | 4 mm slice of the ring gear. **Print this first** to test the mesh on your motor gears |

Every part comes out of OpenSCAD in print orientation and needs no supports.

### Camera
By default the camera looks straight out along the axle with the lens tip at the ball's centre (`cam_tilt = 0`). A 180° lens sees the front half of the tread band; a ~220° fisheye sees all of it. Set `cam_tilt = 90`, `cam_pcb_z = 0` for a sideways-looking camera (e.g. down at the contact patch).

The default board is 32 × 32 mm with M2 holes 28 mm apart. Change `cam_board` and `cam_holes` to match your Arducam board.

### Bill of materials
- 2× 6807-2RS bearings (35 × 47 × 7 mm)
- 6× M3×16 screws and nuts (ball clamp, also joins the ring gear to the hub)
- 3× M3×10 screws (camera mount)
- 4× M2×6 screws (camera board)
- 2× M8 nuts and 1 washer (lock nut under the axle base, clamp nut on top)

### Assembly
Nothing still sits between the motor gears except the stud. Every still part passes through the ring gear, so the ring gear can go on first.

1. Fit `ring_gear` onto the motor gears, flat lip facing forwards.
2. Feed the camera cable out through a hole in the gearbox face between the motor gears (at `cable_exit_r`), up through the exit hole in `axle_base` and along its groove.
3. Run an M8 lock nut down the stud until it's about 0.5 mm in front of the motor gears. Put `axle_base` over it (the nut sits in the pocket in its back, groove facing forwards), then `axle_tube` on top (pins in holes, cable up its slot). Add a washer and the M8 nut down the tube. Turn the pair so the cable groove points between the motor gears, then tighten with a 13 mm deep socket.
4. Press a bearing into each end of the hub and slide it onto the tube.
5. Screw `camera_mount` onto the tube end (3× M3×10, through the hex-key holes); this holds the hub on. Fit the camera and plug in the cable.
6. Cut the ball flat, 25 mm in from the end with the old hole. Push a nut into each clamp segment, feed the segments in through the hole with the nuts facing the centre, and press the ball into the cup.
7. Fit six M3×16 screws from behind the ring gear lip, through the hub and into the segment nuts. Tighten them evenly.

![Exploded](images/drive_exploded.png)

### Key dimensions (defaults)
- Ball centre: 81 mm in front of the gearbox face; front of the ball at 156 mm
- Ring gear: Ø71.5 outside, 62 teeth, sits 4 mm off the gearbox face
- Hub/cup: Ø127
- Centre stud: cut to stick out 35–42 mm from the gearbox face

---

## 4. TPU ball with marker dots (`tpu_tread_ball.scad`)

A 3D-printed alternative to the cast silicone ball, with marker dots inside for the camera and a flex band round the middle. It **bolts straight onto the hub**, so you don't need the clamp segments.

![TPU ball](images/tpu_cutaway.png)

- **Mounting:** a 5 mm flange inside the back has six M3 nut pockets lined up with the hub's six holes. Push a nut into each pocket, sit the ball in the cup, and fit six M3×16 screws from behind the ring gear lip, through the hub, into the nuts.
- **Flex band:** round the middle (50 mm wide, where the ball meets the ground) the inside has a pattern of ~300 shallow triangular pockets, about 12 mm triangles with 2 mm ribs.
  - The panels are 2.1 mm thick against 3.5 mm elsewhere, which makes them about 4–5× less stiff in bending. Under a tread groove they go down to 0.9 mm.
  - The ribs act as hinges, so the ball deforms mainly in the middle band, and the triangles keep that even all the way round.
- **Markers:**
  - About 200 dots sit on the rib crossings in the flex band, where they move clearly as the panels flex. About 190 more are spread over the rest of the inside.
  - `dimple` (default): small pits. Brush paint over them and wipe clean, and the paint stays only in the pits.
  - `bump`: small domes to dab paint onto.
  - Paint white markers on black TPU.
- **Front opening + `front_cap`:** a closed sphere can't be printed without supports inside, so the ball is open at the front (Ø84) and a black cap snaps in to keep the light out. No surface overhangs more than 45°.
- **Triangle orientation:** one edge of each triangle runs straight along the axis and the others at 30°, so the pocket edges print without supports.
- **Print:**
  - Tyre: cut face down, TPU 95A or 85A, 3–4 walls, slow.
  - Cap: face down, in PLA or TPU.
  - No supports for either.
- **Export:** use OpenSCAD's Manifold renderer; CGAL is very slow with hundreds of pockets and dots.
- **Checks:** all six screw lines run clear through the ring gear lip, the hub and the flange, and the ball touches nothing on the drive except the hub floor and cup.

![TPU ball bolted to the drive](images/tpu_on_drive.png)

---

## 5. MuJoCo simulation (`sim/`)

`sim/` is a MuJoCo model of this wheel. The skin has the TPU ball's thickness (or the cast ball's), with TPU or silicone material properties. It has one skin node per painted marker and a still fisheye camera at the centre. It includes an X/Z rig scene that rolls the wheel over the [3D-textures](https://github.com/shepai/3D-textures) blocks, and a rover scene on procedural terrains, with Gymnasium tasks and dataset scripts. See [`sim/README.md`](sim/README.md).

---

## Measure before printing

These were taken from a photo and descriptions, so check them on the real gearbox:

1. **Gear module.** Count the teeth on a motor gear and measure across the tips. For module 1 the tip diameter is (teeth + 2) mm, e.g. 20 teeth gives 22 mm. If it isn't, change `gear_module`. Then print `ring_test` and try it on the motor gears.
2. **Centre stud.** It's assumed to be M8 and fixed. If it spins, the camera would turn with it, and the axle needs anchoring to the gearbox face instead.
3. **Motor gear position.**
   - `pinion_front` (12 mm): distance from the gearbox face to the front of the motor gears.
   - `pinion_angles`: where the gears sit.
   - Nothing else on the face within Ø72 may stick up more than 4 mm.
4. **Cable direction.** `cable_angle` must point between two motor gears. The file stops with an error if it doesn't.
5. **Camera board.** Check `cam_board` and `cam_holes`.

## Verification notes

Neither .scad file has been compiled here; render each part (F6) before printing. Both designs were checked against an independent numerical model:

- **Gear mesh:** a motor gear rolled through a full tooth against the ring gear shows no overlap and a steady 0.07–0.08 mm of play.
- **Clearances:** nothing that turns comes within 1.7 mm of anything still.
- **Assembly:** every still part passes through the ring gear, and nothing still reaches between the motor gears except the stud.
- **Printing:** all parts print without supports, with only short bridges.
- **Mold fill:** a simulated fill shows no trapped air with the core vents in place.

Rendering the full mold halves takes a few minutes with OpenSCAD's default CGAL renderer; a recent development build with the Manifold renderer is much faster.
