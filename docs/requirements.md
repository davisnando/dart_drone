# Tube drone requirements (agreed 2026-12-16, Nando)

## Airframe
- Wingless dart. Tube ~35 cm long, ~50 mm ID; body ~46 mm OD.
- Existing 40x40 FC/ESC (STM32F405, 2S-4S, ~30 A) mounted lengthwise; motor angle sensor board at motor.
- All-up mass < 250 g (Norway, EASA open A1; operator registration needed because of camera; 120 m max).

## Propulsion and control
- One folding swashplateless pusher prop at the rear; carries the full weight in all flight (thrust-borne).
- Prop cyclic: pitch/yaw. Two all-moving front fins, ~40x40 mm each: roll. Sizing: they hold roll against prop torque (~0.022 N·m, 5" prop) only above ~20 m/s; below that the body spins fast (many rev/s) and video spins (accepted by Nando, 2026-12-16).
- No rear fins/vanes: accepted that the body rolls/spins at low speed and that the airframe is aerodynamically unstable (prop cyclic must actively stabilise, rocket-TVC style).
- Hover: nice-to-have only.
- Flight time: as long as possible (expect a few minutes; thrust-borne).

## Launch
- Compressed-air tube, gentle exit. Rated tank, regulator, relief valve, gauge; low pressure; no PVC.
- Interlock: remove-before-flight pin cutting motor power + tube-wall switch; FC arms only after exit; ~0.3 s delayed spin-up.
- After exit: vectored-thrust climb, then pitch over to forward flight.

## Landing and failsafe
- Landing: motor cut low (~2 m) over grass; prop folds on stop. Nose, camera mount and fins must survive repeated ~2 m drops (~0.5 J est.).
- Link loss: cut motor immediately. No altitude limit beyond the legal 120 m ceiling (Nando's decision). Accepted risk: a failsafe drop from height hits much harder than a normal ~2 m landing, so fly over empty ground. Sizing: end-first impact ~23 m/s / 62 J from 30 m, ~43 m/s / 200 J from 120 m; re-confirmed by Nando 2026-12-16 with these numbers.

## Video
- Recording only for bench/tethered; digital FPV later. Camera/FPV and battery chosen in sizing.

## Rejected alternatives (for context)
- Pop-out wings (swing wing), tail-sitter, rear wash vanes, spring launcher, parachute, controlled-descent failsafe.
