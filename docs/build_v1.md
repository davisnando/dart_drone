# Build guide: v1 test airframe (non-folding)

Placeholder motor: 3505 (bell ~42 mm, M3 on 19x19). Before printing the tail, set
`MOTOR_PATTERN`, `MOTOR_CENTER_HOLE` and `MOTOR_BELL_D` in `cad/airframe.py` from the real
motor and re-run `python cad/airframe.py`. Prop: 5" on the monocopter's hinged hub.

## Print
| Part | Material | Orientation | Notes |
|---|---|---|---|
| nose | PLA or PETG | standing on its rear face | 2 perimeters, 15% gyroid; camera pocket faces the bed top |
| battery_bay | LW-PLA (foamed) | standing on its front face | 2 perimeters, 0% infill; check wall ≥ 0.9 mm |
| electronics_bay | LW-PLA | standing on its front face | rails need a 1.9 mm slot: test-fit the board before gluing anything |
| tail | PLA or PETG | standing on the motor face | 4 perimeters around the motor holes |
| hatch_cover | LW-PLA | outside face down | |
| fin x2 | PLA (or cut from 1 mm CF plate) | flat | hub drilled for the servo horn screw |
| guard | PLA | ring flat on the bed | bench/tether only |
| tether_collar | PLA | flat | test fixture: clamps on the battery bay, 3-point bridle to a swivel |

Weigh every part and enter the real mass in `sizing/budget.py`.

## Assemble (nose to tail)
1. **Nose:** press the O4 camera into the nose pocket; VTX board behind it. Fit both servos back to back in the cradle, outputs out through the side holes. Fit the fins to the servo horns from outside, centre them at 0°.
2. **Battery bay:** strap (Velcro, 10 mm) through the two floor slots. LiPo on the floor, leads rearward to the ESC. Hatch cover held by the same strap.
3. **Electronics bay:** slide the 40x40 FC/ESC into the rails, components with tall caps near the centre line. ELRS RX and GPS on the top of the board's free side. Antennas out through a slot, away from the prop.
4. **Tail:** motor on the face (M3), angle sensor board behind the motor face, wires through the centre slot.
5. **Join** the sections with the slip couplers and 2x M2 x 6 per joint.
6. **Guard:** three struts to the tail bosses, M2.

## Before power-on
- Remove-before-flight pin in, prop off for the first power-up.
- Check CG on a knife edge against `sizing/BUDGET.md`.
- Then follow `docs/bench_test.md`.
