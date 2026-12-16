# Build guide (v2 plane)

Before printing the tail, set `MOTOR_PATTERN`, `MOTOR_CENTER_HOLE` and `MOTOR_BELL_D` in `cad/airframe.py` from the
real motor and re-run `python cad/airframe.py` (CadQuery). `python cad/drawing.py` redraws `cad/plane_v2.png`.

## Print
| Part | Material | Notes |
|---|---|---|
| nose | LW-PLA | camera pocket; battery may slide into it to trim CG |
| battery_bay, hatch_cover | LW-PLA | |
| electronics_bay | LW-PLA | test-fit the board in the rails first |
| tail_extension | LW-PLA | |
| tail | LW-PLA | two M2 bosses on top for the plug-in tail; glue the 1.5 mm CF motor plate on the face |
| wing_saddle | LW-PLA | press 4 brass bushings (5 x 4.1 mm) into the spar bosses; clamp M3 underneath |
| wing_root_horn x2 | PLA | clamp on the spar next to the bushing, M2 pinch screw |
| vtail_mount / fin_mount | LW-PLA | plug-in tail, two M2 screws into the tail bosses |
| guard | PLA | bench only (remove the tail plug-in to fit it) |

Countersink the M2 coupler screws so the saddle slides over the joints.

## Foam (3 mm Depron)
Templates in `cad/templates/`: `wing_panel_x2.dxf`, `vtail_panel_x2.dxf`, `fin_x1.dxf`.
- With the V-tail: ~5% camber. V-tail off (tailless plank): a second pair of panels with a reflexed trailing edge
  (last 20% bent up ~5°) instead of camber.
- Tape the leading edges. Glue each panel to its spar along the 25% chord line.
- V-tail panels and fin: bendable trim tab on the trailing edge.

## Assemble
1. Spars through the saddle bushings, horns on, pushrods to the two wing servos in the saddle deck.
2. FC/ESC in the rails, RX and GPS on top, antennas away from the prop. Saddle servo leads into the body through the deck hole.
3. Motor on the plate, angle sensor behind it.
4. Join the sections (slip couplers, 2x M2 countersunk per joint). Plug in the tail you are flying.
5. Slide the saddle to the x position for the setup (`sizing/BUDGET.md` §1), clamp, then balance on the spar line and
   fine-trim with the battery. Mark each setup's saddle position on the body.
Then `docs/bench_test.md`.
