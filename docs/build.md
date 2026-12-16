# Build guide (v2 plane)

Before printing the tail, set `MOTOR_PATTERN`, `MOTOR_CENTER_HOLE` and `MOTOR_BELL_D` in `cad/airframe.py` from the
real motor and re-run `python cad/airframe.py` (CadQuery). `python cad/drawing.py` redraws `cad/plane_v2.png`.

## Print
| Part | Material | Notes |
|---|---|---|
| nose | LW-PLA | camera pocket; battery may slide into it to trim CG |
| battery_bay, hatch_cover | LW-PLA | |
| electronics_bay | LW-PLA | test-fit the board in the rails first |
| wing_section | LW-PLA | 80 mm long, a 20.6 mm hole with an inner collar on each side for the disc |
| spacer_10 x2, spacer_20 | LW-PLA | 40 mm of rings in all; stack them in front of / behind the wing section to set the wing x |
| pivot_frame | PLA | glued inside the wing section: 4 brass bushings for the half-shafts, two servo cradles |
| pivot_disc x2 | PLA | 20 mm, flush with the body skin; turns with the half-shaft; horn inside; 2 M2 heat-set inserts |
| tail | LW-PLA | two M2 bosses on top for the plug-in tail; glue the 1.5 mm CF motor plate on the face |
| wing_root_hub x2 | PLA | 20 mm round boss + rib gripping the foam; root face follows the body curve; 2 counterbored M2 holes; carbon spar glued in |
| vtail_mount / fin_mount | LW-PLA | plug-in tail, two M2 screws into the tail bosses |
| guard | PLA | bench only (remove the tail plug-in to fit it) |


## Foam (3 mm Depron)
Templates in `cad/templates/`: `wing_panel_x2.dxf`, `vtail_panel_x2.dxf`, `fin_x1.dxf`.
- With the V-tail: ~5% camber. V-tail off (tailless plank): a second pair of panels with a reflexed trailing edge
  (last 20% bent up ~5°) instead of camber.
- Tape the leading edges. Glue each panel to its spar along the 25% chord line.
- V-tail panels and fin: bendable trim tab on the trailing edge.

## Assemble
1. Press 4 brass bushings (5 x 4.1 mm) into the pivot frame, servos into its cradles, glue the frame into the wing
   section. Melt 2 M2 heat-set inserts into each pivot disc. Glue a 4 mm carbon half-shaft (~20 mm) into each disc,
   push it through the bushings from outside: the disc sits in the side hole, flush with the skin. Straight 1 mm
   pushrods from each servo arm to the horn on its disc.
2. Wings: glue the root hub and a 4 mm carbon spar (to ~50% semi-span) into each foam half. To fit a wing, hold the
   hub on its disc and drive 2 M2 x 12 screws into the inserts. To remove it, undo the 2 screws.
3. FC/ESC in the rails, RX and GPS on top, antennas away from the prop.
4. Motor on the plate, angle sensor behind it.
5. Join the sections (slip couplers, 2x M2 countersunk per joint). Plug in the tail you are flying.
6. Stack the spacer rings for the setup (`sizing/BUDGET.md` §1: mm of spacers in front of the wing section, the rest
   behind), balance on the pivot line and fine-trim with the battery.
Then `docs/bench_test.md`.
