# Build plan

Agreed with Nando on 2026-12-16. Requirements live in `docs/requirements.md`; sizing lives in `sizing/`.

Scope: hobby camera platform only. No payload release, no target homing, no impact guidance.

## 1. Sizing and feasibility (in progress)
- Mass, CG and power budget: `sizing/budget.py` -> `sizing/BUDGET.md`. Update it with every design change.
- Prop size and battery choice, flight time estimate.
- Roll: motor torque vs front-fin authority at different airspeeds.
- Fit check: 40x40 board and battery in a ~46 mm OD body.
- Rules: Norway / EASA open A1, sub-250 g, operator registration (camera).
- Ends in a go/no-go and a list of what to weigh or measure first.

## 2. Non-folding test airframe
- Printed body with the final outer shape; fixed fins and fixed (non-folding) prop.
- Firmware: adapt the single-propeller ArduPilot fork to this layout
  (pitch/yaw from prop cyclic, roll from the two front fins).
- Bench: thrust stand (thrust, power, cyclic authority), fins, arming interlock, failsafe. Prop guarded.

## 3. Tethered tests, then free flight
- Tethered tests and tuning, then free flight over an open grass field.
- Onboard recording first; digital FPV once it flies reliably.

## 4. Folding parts and the tube
- Folding hinged prop and folding fins.
- ~35 cm tube with a low-pressure compressed-air launcher.
- Interlock: remove-before-flight pin, tube-exit switch, ~0.3 s delayed spin-up; motor only starts clear of the tube.
- Staged launch tests.

## Safety, all phases
- Prop guarded on the bench and tethered; nobody in the launch line.
- Link loss: motor cut (see requirements; drop energy numbers in `sizing/BUDGET.md`).
- Fly only where the open category allows: VLOS, max 120 m, not over assemblies of people. FPV needs an observer.
