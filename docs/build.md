# Build guide (v2 plane)

Before printing the tail, set `MOTOR_PATTERN`, `MOTOR_CENTER_HOLE` and `MOTOR_BELL_D` in `cad/airframe.py` from the
real motor and re-run `python cad/airframe.py` (CadQuery). `python cad/drawing.py` redraws `cad/plane_v2.png`.

## Print
| Part | Material | Notes |
|---|---|---|
| nose | LW-PLA | camera pocket; battery may slide into it to trim CG |
| battery_bay, hatch_cover | LW-PLA | |
| electronics_bay | LW-PLA | test-fit the board in the rails first |
| wing_section | LW-PLA | side slots for the spars, floor rails, row of M2 lock holes |
| tail | LW-PLA | two M2 bosses on top for the plug-in tail; glue the 1.5 mm CF motor plate on the face |
| wing_carriage | LW-PLA | press 4 brass bushings (5 x 4.1 mm) into the two towers; servos drop into the cradles on their sides |
| pivot_sleeve x2 | PLA | glued on each spar stub just outside the body; D-flat + tapped M2 hole |
| wing_root_hub x2 | PLA | round boss with D-socket + rib gripping the foam; wing spar glued in behind the socket |
| wing_root_horn x2 | PLA | clamp on the spar next to the bushing, M2 pinch screw |
| vtail_mount / fin_mount | LW-PLA | plug-in tail, two M2 screws into the tail bosses |
| guard | PLA | bench only (remove the tail plug-in to fit it) |


## Foam (3 mm Depron)
Templates in `cad/templates/`: `wing_panel_x2.dxf`, `vtail_panel_x2.dxf`, `fin_x1.dxf`.
- With the V-tail: ~5% camber. V-tail off (tailless plank): a second pair of panels with a reflexed trailing edge
  (last 20% bent up ~5°) instead of camber.
- Tape the leading edges. Glue each panel to its spar along the 25% chord line.
- V-tail panels and fin: bendable trim tab on the trailing edge.

## Assemble
1. Servos into the carriage cradles. Slide the carriage into the wing section. Push each 4 mm spar stub (~75 mm) in
   through its side slot and both towers (left wing on the front stub, right wing on the rear), horn on each stub inside,
   straight 1 mm pushrods from each servo arm to its horn. Glue a pivot sleeve on each stub end outside the body.
2. Wings: glue the root hub and a 4 mm spar (to ~50% semi-span) into each foam half. To fit a wing, slide its hub
   over the sleeve and drive one M2 x 10 screw up from below. To remove it, undo that screw and pull.
3. FC/ESC in the rails, RX and GPS on top, antennas away from the prop.
4. Motor on the plate, angle sensor behind it.
5. Join the sections (slip couplers, 2x M2 countersunk per joint). Plug in the tail you are flying.
6. Slide the carriage to the pivot x for the setup (`sizing/BUDGET.md` §1), lock with 2 M2 from below, balance on the
   spar line and fine-trim with the battery.
Then `docs/bench_test.md`.
