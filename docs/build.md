# Build guide (v2 plane)

Before printing the tail, set `MOTOR_PATTERN`, `MOTOR_CENTER_HOLE` and `MOTOR_BELL_D` in `cad/airframe.py` from the
real motor and re-run `python cad/airframe.py` (CadQuery). `python cad/drawing.py` redraws `cad/plane_v2.png`.

## Print
| Part | Material | Notes |
|---|---|---|
| nose | LW-PLA | camera pocket; battery may slide into it to trim CG |
| battery_bay, hatch_cover | LW-PLA | GPS glued in the pocket under the hatch cover, facing up; XT30 rides loose on its lead so the pack can slide to trim |
| electronics_bay | LW-PLA | rails with two slots (FC below, O4 tray above), RX cradle on the floor, 2 ELRS antenna clips, zip-tie bar for the rear bundle; test-fit the board first |
| fc_plate | PLA | default electronics: slides in the lower rail slots; Matek F405-miniTE hangs under it on 4 M2 x 3 nylon standoffs, RX taped on top |
| tail_servo_tray | PLA | default electronics: glued in the tail section, 2 ruddervator servos upright, ESC taped on top of them (keep the pushrods clear) |
| vtx_tray | PLA | slides into the upper rail slots; O4 module on foam tape, coax to the front |
| sensor_mount | PLA | ring glued inside the tail cone ahead of the motor plate; angle sensor on 2 M2 standoffs (16 mm pattern, set from your board), cables through the top notch |
| wing_section | LW-PLA | 80 mm long, a 20.6 mm hole with an inner collar on each side for the disc |
| spacer_10 x2 | LW-PLA | 20 mm of rings in all; stack them in front of / behind the wing section to set the wing x |
| pivot_frame | PLA | glued inside the wing section: 4 brass bushings for the half-shafts, two servo cradles |
| pivot_disc x2 | PLA | 20 mm, flush with the body skin; turns with the half-shaft; horn inside; 2 M2 heat-set inserts |
| tail | LW-PLA | two M2 bosses on top for the plug-in tail; glue the 1.5 mm CF motor plate on the face; O4 antenna exits through the 3.2 mm boss on top, in a short heat-shrink sleeve |
| wing_root_hub x2 | PLA | root fairing: 0.5 mm shell lofted from a fat 22% section over the disc to the airfoil 14 mm out; root face follows the body; 2 M2 screw towers (ball-end key through two holes underneath); spar tube. `wing_root_hub_reflex` for setup B |
| vtail_mount / fin_mount | LW-PLA | plug-in tail with faired root sockets (13% to NACA 0008 over 10 mm), two M2 screws into the tail bosses |
| guard | PLA | bench only (remove the tail plug-in to fit it) |


## Foam cores (hot-wire cut EPS, ~20 kg/m³)
Templates in `cad/templates/`: planforms (`wing_panel_x2.dxf`, `vtail_panel_x2.dxf`, `fin_x1.dxf`) and 1:1 root/tip
sections for the hot wire, with the spar hole marked: `wing_root/tip_naca3409.dxf` (V-tail setup),
`wing_root/tip_reflex9.dxf` (V-tail off, tailless), `vtail_root/tip_naca0008.dxf`, `fin_root/tip_naca0008.dxf`.
- Wing: NACA 3409 (3% camber, 9% thick) for setup A; 9% reflexed section (Cm0 about +0.02) for setup B. Each core
  runs from the fairing's end wall to the tip.
- Drill or melt the 4 mm spar hole at 25% chord, about 35% of the semi-span deep. Tape the leading edges; optional light film.
- V-tail (default electronics): cut the ruddervator free at 30% chord along the line in the template, tape hinge on top, horn on the underside.
- V-tail and fin: NACA 0008 cores, glued to the end walls of the faired sockets on the mount. Trim tab: a strip of
  0.5 mm ply or tape-hinged balsa on the trailing edge.

## Assemble
1. Press 4 brass bushings (5 x 4.1 mm) into the pivot frame, servos into its cradles, glue the frame into the wing
   section. Melt 2 M2 heat-set inserts into each pivot disc. Glue a 4 mm carbon half-shaft (~20 mm) into each disc,
   push it through the bushings from outside: the disc sits in the side hole, flush with the skin. Straight 1 mm
   pushrods from each servo arm to the horn on its disc.
2. Wings: glue the 4 mm carbon spar into the root fairing's spar tube and into the foam core (to ~35% semi-span), core
   against the fairing's end wall. To fit a wing, hold the fairing on its disc and drive 2 M2 x 12 screws into the
   inserts with a ball-end key through the two holes underneath. To remove it, undo the 2 screws.
3. FC/ESC in the rails, RX and GPS on top, antennas away from the prop.
4. Motor on the plate, angle sensor behind it.
5. Join the sections (slip couplers, 2x M2 countersunk per joint). Plug in the tail you are flying.
6. Stack the spacer rings for the setup (`sizing/BUDGET.md` §1: mm of spacers in front of the wing section, the rest
   behind), balance on the pivot line and fine-trim with the battery.
Then `docs/bench_test.md`.
