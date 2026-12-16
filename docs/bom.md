# Bill of materials: step 2 test airframe (non-folding)

Prefer off-the-shelf. Masses are what `sizing/budget.py` assumes; replace with scale readings.

| Item | Qty | Choice / spec | Mass each | Status |
|---|---:|---|---:|---|
| FC + FOC ESC 40x40 (STM32F405, 2-4S, 30 A) | 1 | Nando's board | 12 g (guess) | have |
| Motor angle sensor board | 1 | Nando's board | 2 g (guess) | have |
| Motor | 1 | Standard 5" quad motor, 16x16 M3 mount | ~32 g (2306 est) | have; model + KV TBC |
| Prop | 1 | 5" 2-blade on a hinged swashplateless hub (as the monocopter) | 6 g (guess) | reuse/print |
| Battery | 1 | Depends on motor KV, see below | | to choose |
| Fin servos | 2 | Micro digital servo, metal gear, <= 22 x 10 x 17 mm, ~4 g | 4 g | to buy |
| Camera / VTX | 1 | DJI O4 Air Unit (camera module 13.4 x 12.4 x 16.5 mm) | 8.2 g (spec) | to buy (later) |
| Recording camera for bench/tether | 1 | Any small action/thumb cam, until FPV goes in | | optional |
| Receiver | 1 | ExpressLRS nano | 1-2 g | to buy |
| GPS | 1 | M10 mini (optional) | 5 g | optional |
| Screws | 8 | M2 x 6 (couplers), M3 x 6 (motor), M2 for guard struts | | |
| Filament | | PLA/PETG (nose, tail, guard, fins), LW-PLA (bays) | | |

## Battery depends on the motor KV
Hover needs roughly 15,700 rpm on a 5" prop (see `sizing/BUDGET.md`). Loaded rpm ≈ KV x V x 0.75.

| Motor KV | Pack voltage needed | Sensible pack | Ideal hover time |
|---|---|---|---|
| ~2900 | 2S (7.4 V) | 2S1P 18650 Li-ion, ~97 g | ~20 min |
| ~1900 | 3S (11.1 V) | 3S 650 mAh LiPo, ~58 g | ~10 min |
| ~1400 | 4S (14.8 V) | 4S 450 mAh LiPo, ~58 g | ~9 min |

A typical 2306 quad motor is 1700-2700 KV, so 3S or 4S LiPo is the likely match. That also saves ~40 g against the Li-ion pack.
