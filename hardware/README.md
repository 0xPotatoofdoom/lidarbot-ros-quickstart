# Hardware: printed parts for the rover

CadQuery scripts for everything printed for the Yahboom MicroROS V2 here: side panels between the
plates, the electronics boxes, the round display's box, the camera head's IR bracket, the wheel
encoder mount, the towed Swiffer hitch, and test clips. Each script writes its STL (and STEP) to
`cad/out/`, which is committed so you can print without running anything. `sim/` has the placement
and fit checks. Run everything from this folder:

```bash
cd hardware
uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python cadquery numpy matplotlib
.venv/bin/python cad/side_panels.py
```

**Yahboom's models are not included.** Several scripts fit parts to Yahboom's STEP models of the
rover (`cad/yahboom/microros_v2_ptz.step`, `microros_v2_no_ptz.step`), which are theirs: download
them from Yahboom's MicroROS V2 resources and put them in `cad/yahboom/` (git ignores the folder).
Then build the indexes the scripts read:

```bash
.venv/bin/python sim/inspect_step.py cad/yahboom/microros_v2_ptz.step   # -> microros_v2_ptz.parts.json
.venv/bin/python sim/plate_geometry.py                                  # -> cad/yahboom/plates.json
```

STEP axes are x lateral, y up, z forward. The models are surface shells with no solids or part
names, so `inspect_step.py` indexes each shell by bounding box and area.

## Vacuum mount study (the folder's first job)

A shell to carry a handheld mini vacuum nozzle-down at the rover's front. `sim/placement.py` is a
quasi-static placement study (tipping, caster load, collisions, lidar and camera occlusion); values
marked `EST` are estimates to replace with measurements. Results are in `sim/out/`.

Key geometry fact: drive wheels are near the FRONT (axle 58 mm ahead of centre), with a single
rear ball caster. Weight at the front unloads the caster; past the axle the rover tips forward.

## Side panels (between the main plates)

`cad/side_panels.py` builds two snap-in panels that close the 45 mm gap between the top and
bottom plates, following Yahboom's exact plate outlines:

- `cad/out/panel_rear.stl` — U-shaped wall from behind one wheel, round the back, to behind the
  other. Slides forward and snaps onto the two rear standoffs. Vents in both side walls; half-moon
  cable notch (r 6) in the top edge at x -42, rover's right (`TOP_CABLE_NOTCH`). Rear wall 4.0 mm (`REAR_WALL`; the 2.4 mm print snapped into three when pried off). Zip-tie pull
  points at both rear snap clips (`ZIP_PULLS`): a 2.2 × 5 mm slot through the exterior wall on each
  side of the web that runs out to the snap column, meeting a matching slot through that web (y -24).
  Thread a zip tie in one exterior slot, through the web and out the other; pulling the loop straight
  back loads only the web and snap clip. Orange Pi antenna (`ANTENNA`, Ø5 × 63 mm rod): three
  up-facing U-clips on the Pi shelf, along the Pi's inboard long edge between the Pi (x -20) and the
  caster block (x -11.5); the shelf is widened inboard to carry them. Press the rod straight down
  into the clips; it runs the shelf's full length beside the board. Carries the Pi shelf (below) and a charge-jack holder: the battery
  pack's barrel charge socket sits in a 12 mm hole low on the rover's left (x 41, centre y -37.3),
  face flush with the outside, its body in a U-cradle cinched with a zip tie through the tunnel under
  it, so a charger plugs straight in without the dock. The cradle stands on the panel's bottom edge
  and a 2 mm web ties it into the rear-left snap clip (mirror of the Pi shelf); it sits 2.5 mm right
  of the DS18B20 holder and ~10 mm below that board's header plugs (`CHARGE_JACK`, `add_charge_jack()`).
- `cad/out/panel_front.stl` — across the nose between the wheel notches. Slides back and snaps
  onto the two front standoffs (clips trimmed to clear the motor brackets).

Panels are 44.6 mm tall (0.2 mm clearance top and bottom), 2.4 mm walls, printed footprint-down
with no supports. `sim/check_panels.py` reports clearance to every rover part; `sim/preview_panels.py`
renders `cad/out/panels_preview.png`. The sides beside the wheels stay open for the motor shafts.

## Sensors

- **BME280**: in the right sensor box with the display (see "Right sensor box" below).
- **DS18B20 terminal board** (20 × 23 mm): slide-in rails on the rear panel's inner face, right
  of the rear-centre standoff at (0, -76.5), 2.8 mm clear of it (`TERM_HOLDER`). Board turned so the header points +x; probe wires
  leave -x toward the battery. Slide the board in from -x before fitting the panel.
- **Fit tests** (`cad/test_pieces.py` → `test_rear_clip.stl`, `test_front_clip.stl`): short
  full-height slices of each panel round one standoff.

All clips are full panel height so nothing prints as an unsupported ledge; rails have 45°
support wedges.
- **IR TX + RX**: moved to the camera head (see below); the front panel is plain
  (`IR_ON_FRONT_PANEL = False` in `side_panels.py`; set True to bring the flat-pad nose mount back).

## Wheel encoders (MT6701 "V1352", 23 × 23 mm, holes 17.2 mm square)

`cad/wheel_encoder_mount.py` → `encoder_bracket_left/right.stl` + `magnet_carrier_gap{1.0,1.5,2.0}.stl`.
Each bracket screws down on the two outer motor-bracket screws (x ±49.5, z 43 / 73; use screws ~2 mm
longer), bridges 4 mm over the tyre and drops outside the wheel, holding the board chip-in on the axle
(4 × M2 self-tappers, header J1 up through the wire slot). The carrier glues over the hub screw head and
holds the disc magnet 1.0/1.5/2.0 mm from the chip — print all three, keep the one with the best
signal (MT6701 wants roughly 0.5–3 mm). Adds ~10 mm per side to the rover's width (wheels ±99.2 → ±108.9).
Print brackets on their side (flat section on the bed), carriers socket-down.

## Pi Zero 2W (Orange Pi Zero 2W) shelf

Part of `panel_rear.stl` (`PI_SHELF`): a 2 mm shelf moulded onto the bottom of the rear wall, left of
the caster block, running forward under the battery (Pi at x -50..-20, z -74.5..-9.5) on four 2.5 mm
bosses (M2.5 × 6 self-tappers). The shelf is widened outboard to join the base of the rear snap clip
(stops 0.5 mm short of the standoff's slide-in path), stiffening that corner. Goes in with the panel; prints flat on the bed with it. GPIO header on
the outboard edge so the Dupont plugs stand up beside the battery (6 mm clear); USB / power ports face
the middle; SD card end toward the rear wall (1 mm clear). A mini-HDMI plug would hit the centre post
(not needed headless).

## Right sensor box: BME280 + GC9A01 display

**Sides:** in the STEP's axes (x lateral, y up, z forward) **+x is the rover's LEFT** seen from behind.
Elsewhere in this README "left/right" follow the STEP's x sign unless they say "rover's". This box sits
on the rover's right (-x); it is designed on +x and mirrored in `right_box.py`.

`cad/right_box.py` → `right_box_base.stl`, `right_box_lid.stl` (built from `sensor_box.py` and
`display_box.py`). Top plate rear corner on the rover's right (x -83.5..-25). The GY-BME280 sits on two M2 posts on the floor with its
pins over the slot; the round display sits in a pocket in the 4.6 mm lid's underside: its glass (Ø35.6 circle
plus the black flex-cable strip on the pin side, an 11.8 × 4 mm rectangle whose flat edge is 6 mm from
the PCB edge and ~3 mm proud of the circle, `STRIP`) press-fits up through a plain circular opening
(glass Ø + 0.5 mm, `GLASS_FIT`) and ends 0.8 mm below the lid top, the PCB rim bears on the pocket
ceiling, and two M2 self-tappers go up through the tab holes into 2.2 mm blind pilots; ~9 mm above the BME280; its plugs
hang at the back of the box, 22 mm from the BME280. Plug the display leads on, screw it to the lid,
then drop the lid on. The display's backlight sits above the BME280: expect it to read a little warm
unless the vents keep up.

## Left power box: battery wiring cover

`cad/left_box.py` → `left_box_base.stl`, `left_box_lid.stl`. Rover's left rear corner (+x), same base
as the right box (slot hole, snap clips on both lidar standoffs, rear-left standoff screw). 46 mm tall
so the battery leads can come up the slot and plug straight into the lidar stack bottom board's DC jack
(on this edge, ~33 mm up), all hidden: the inboard wall is open across the slot from the floor to 4 mm
under the lid. A window in that wall clears the board's slide switch (lever at z -44..-41). Nothing
mounts inside; the INA228 sits hidden under the top plate. Vents high in the outer and front walls.

Motor wires come up through both slots and run to the lidar stack. Each box is a plain box whose
floor has a hole matching its top-plate slot exactly, plus a 29 × 10 mm opening at the bottom of the
inboard wall (nearest the lidar tower) for the cables and connectors (`sensor_box.slot_openings()`,
`WALL_OPENING`). BME280 and display leads drop down the same slot. Each box is held by its one
standoff screw plus two snap clips (like the panel clips) on the lidar tower standoffs (Ø4.2 at x ±29,
z -13.5 beside the box and z -62.5 on a short arm behind it; openings face the tower). Set the box down
~5 mm outboard and slide it in until both clips snap, then fit the screw (`add_standoff_lips()`,
`LIDAR_POSTS`).

## Camera case + IR TX/RX (pan-tilt head)

`cad/camera_ir_bracket.py` → `camera_ir_case.stl` (~15 g PETG). Prints upright, as mounted, open
bottom on the bed, no supports: the walls run down to one flat bottom, the wings' undersides slope at
45° out from the side walls, and the top wall and the lens window's top are short bridges (the fin
rules out the first version's front-face-down printing). Encloses the ESP32-CAM stack
(camera board + programmer board behind it): slides down over it from above, covering front, sides and
top; the tilt bracket closes the back and the bottom stays open for the USB plug and SD card. Two 1 mm
catches at the bottom of the side walls snap under the rear board's bottom edge; two ribs inside the
front rest on the camera board's face (below the header pin tips). Square window for the lens.
IR boards mount behind wings that are part of the front plate, on M2.5 self-tappers into 1.5 mm
bosses on the wing's back. The wings are 4 mm thick (`WING_T`; the first print's 1.6 mm gave the
screws nothing to hold), so each pilot is 4.9 mm deep: use M2.5 × 6. The LED / receiver bends
forward over the board's top edge into a notch open at the top of the wing (the first print's closed
window had to be cut off), header and plugs hanging down. TX on the right (+x), RX on the left. Pan is unrestricted;
keep tilt-down to ~30° (1.6 mm clearance at 30°; at 35° the case's bottom and wings hit).

A divider fin is part of the case: 2 mm thick on the top wall between the TX LED and the RX
receiver, rising 9.5 mm above the IR boards' tops and reaching 8 mm past the front face, sloping back
underneath at 45° so it stays 69° above the lens axis, out of the picture. Measured with a glued-on
block in its place: our own Sharp frames echoed back 9 of 10 times without it, 0 of 20 with it (even
with a person in front); the IR software also ignores the receiver while sending (`onboard/ir_link.py`
in the rover repo).

## Swiffer tow hitch (`cad/swiffer_hitch.py`)

Pulls a Swiffer Sweeper head behind the rover by its bottom pole section; the head's own floor joint
and weight keep the pad flat. Three prints, no supports:

- **Mount** (~23 g, prints upside down, flat top on the bed): a 5 mm frame that snaps onto the lidar
  mounting plate, no screws. The lidar drops through a square cutout open at the front (42 mm wide, ~1.5 mm
  clear of the 38.5 mm base each side and of the 40 mm head), a window leaves the board's OLED visible, and pockets underneath clear the
  plate's four screw heads. It grips all four edges: a hook under the back edge, snap clips at the
  front corners and two on each side. To fit: hook the back first, then press the front down until it
  clicks; pry a side clip out to remove. An arm runs straight back at plate level, ~15 mm below the
  lidar head and ~25 mm above the USB and power cables at the board's rear edge, to the swivel 13 mm
  behind the top plate's edge (z -100). A crossbar on the arm is the yaw stop.
- **Yoke** (~8 g, prints upside down): swivels under the arm's end on an M3 x 16 + nylock. An M3 x 10
  driven up through its rear tongue (pilot hole) stands 4 mm proud: the stop post, at +-95 deg.
- **Socket** (~17 g, prints mouth down): the pole's 17.5 mm end slides 50 mm in and its spring button
  (28 mm from the end) clicks into the 7 mm hole on top; chamfered mouth. Hinges in the yoke on two
  M3 x 12 screws through the cheeks, self-tapped ~7 mm into each side of the lug (or an M3 x 35 + nut), free from ~30 deg up to straight down.

Checked against the STEP shells and our printed parts (`--check`), with a 380 mm pole: at the pole's
normal ~12 deg down it clears everything through +-90 deg (18 mm over the top plate at 90); past
~100-105 deg it would reach the lidar tower and board, hence the stops at +-95. Avoid reversing with
the head on (it jackknifes into the stops).
