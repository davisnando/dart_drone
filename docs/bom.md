# Bill of materials (v2 plane)

Masses are what `sizing/budget.py` assumes; replace with scale readings.

| Item | Qty | Choice / spec | Mass each | Status |
|---|---:|---|---:|---|
| Flight controller (default) | 1 | Matek F405-miniTE: 28 x 28 mm, 20 x 20 mount, 5 g, ArduPlane, 10 V BEC for the O4. Hangs under `fc_plate` in the rails | 5 g (spec) | to buy |
| ESC (default) | 1 | 30 A single ESC, AM32 or BLHeli_S, ~24 x 13 mm, on the tail floor | ~7 g | to buy |
| Ruddervator servos (default) | 2 | EMAX ES9251 II, 18 x 7.9 x 16.8 mm, in `tail_servo_tray`; pushrods up through the tail plug-in | 4 g (spec) | to buy |
| Option "moteus": FC | 1 | Matek H743-MINI V3: 36 x 28 mm, 20 x 20 mount, 7 g, CAN port, 8 V BEC for the O4. Same adapter plate | 7 g (spec) | option |
| Option "moteus": FOC controller | 1 | mjbots moteus-c1: 38 x 38 x 9 mm, 8.9 g, 10-51 V, 20 A peak / 5 A cont. uncooled, CAN-FD, ~$69. On `moteus_tray` in the tail section | 8.9 g (spec) | option |
| Option "moteus": encoder | 1 | AS5047P breakout on `sensor_mount` behind the motor + diametric magnet on the shaft end, SPI to the moteus aux port | ~1.5 g | option |
| Option: FC + FOC ESC 40x40 (STM32F405, 2-4S, 30 A) | 1 | Nando's board, straight in the rails; enables swashplateless cyclic and a fixed V-tail. Set `ELECTRONICS = "custom"` in `cad/airframe.py` and `sizing/budget.py` | 12 g (guess) | option |
| Motor angle sensor board | 1 | Nando's board, custom FOC option only | 2 g (guess) | option |
| Motor | 1 | 2205 class, ~2300-2600 KV on 3S, 16 x 16 mount, bell ~28 mm (Nando 22:46) | ~28 g | to buy |
| Prop | 1 | 5" 2-blade on the rigid hinged swashplateless hub | 6 g (guess) | reuse/print |
| Battery | 1 | 3S 450 mAh LiPo, XT30, ≤58 x 31 x 17 mm (e.g. GNB 450 3S, Tattu 450 3S 75C) (Nando 00:03) | ~38 g (spec) | to buy |
| Wing servos | 2 | KST X06 V6: 20 x 7 x 16.6 mm, steel gears, 1.5 kg·cm at 6 V (0.8 at 3.8 V). Power from a 6-8 V BEC, not 5 V | 6 g (spec) | to buy |
| Wing spars | 2 | Carbon tube 4 x 2 mm, ~110 mm (35% semi-span) + 20 mm half-shaft | 4.4 g | to buy |
| Spar bushings | 4 | Brass tube 5 x 4.1 mm, 6 mm long, pressed into the pivot frame | | to buy |
| Wing pushrods | 2 | 1 mm steel, Z-bends, ~25 mm (servo arm to the horn on the disc) | | to buy |
| Screws | | M2 x 6 (couplers, tail plug-in); 4 x M2 x 12 (wing hubs to discs) | | |
| Heat-set inserts | 4 | M2, in the two pivot discs | | to buy |
| Foam | 1 block | EPS ~20 kg/m³ for hot-wire cores (wing NACA 3409 or 9% reflex, tail NACA 0008), LE tape, foam-safe glue | | to buy |
| Hot wire | 1 | Simple bow or table hot-wire cutter + printed/plywood root and tip templates | | have/make |
| Motor plate | 1 | 1.5 mm CF plate, glued to the tail face | 2 g | to cut |
| Camera / VTX | 1 | DJI O4 Air Unit (non-Pro): camera 13.4 x 12.4 x 16.5 in the nose, 30 x 30 x 6 module flat above the FC, 80 mm antenna out of the top behind the wing | 9.2 g with lens mount (spec) | later |
| Receiver | 1 | RadioMaster RP1 V2 (ELRS 2.4 GHz), 13 x 11 x 3 mm under the FC, 65 mm T antenna along the floor | 2.2 g (spec) | to buy |
| GPS | 1 | HGLRC M100 Mini (M10), 15 x 15 x 5.2 mm, glued under the hatch cover facing up (needed for RTL) | 2.6 g (spec) | to buy |
| Filament | | PLA (nose, horns, guard), LW-PLA (bays, wing section, extension, tail) | | |

Layout and clash check: `python cad/interior.py A|B` (every part at datasheet size against the printed parts), drawing `python cad/render.py A interior` -> `cad/render_interior_A.png`. The O4 module sits inside the body: keep the bottom vent slots open and watch its temperature on the bench (it throttles when hot).
