# Build guide (v2 plane)

Before printing the tail, set `MOTOR_PATTERN`, `MOTOR_CENTER_HOLE` and `MOTOR_BELL_D` in `cad/airframe.py` from the
real motor and re-run `python cad/airframe.py` (CadQuery). `python cad/drawing.py` redraws `cad/plane_v2.png`.

## Print
| Part | Material | Notes |
|---|---|---|
| nose | PLA | camera pocket; battery may slide into it to trim CG |
| battery_bay, hatch_cover | LW-PLA | |
| electronics_bay | LW-PLA | test-fit the board in the rails first |
| wing_section | LW-PLA | press 4 brass bushings into the spar holes; servo tray below |
| wing_root_horn x2 | PLA | clamp on the spar, M2 pinch screw |
| tail_extension | LW-PLA | |
| tail | LW-PLA | V-tail slots; glue the 1.5 mm CF motor plate on the face |
| guard | PLA | bench only |

## Foam
Cut 2 wing panels from `cad/templates/wing_panel_x2.dxf` and 2 V-tail panels from `vtail_panel_x2.dxf` (3 mm Depron).
Bend ~5% camber into the wing panels (heat gun over a form), tape the leading edges, glue each panel to its spar at 25%
chord. Cut the elevators at 65% chord on the V-tail, hinge with tape.

## Assemble
1. Spars through the bushings (left panel on the front spar, right panel on the rear spar), horns on the spar ends inside, pushrods to the two wing servos.
2. Elevator servo in the wing section, pushrods in PTFE tubes to the V-tail elevators.
3. FC/ESC in the rails, RX and GPS on top, antennas away from the prop.
4. Motor on the plate, angle sensor behind it.
5. Join the sections (slip couplers, 2x M2 per joint). Balance on the spar line, slide the battery to trim.
Then `docs/bench_test.md`.
