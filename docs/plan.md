# Build plan (v2: hand-launched camera plane)

Scope: hobby camera plane only. No payload release, no target homing, no impact guidance.

1. **Requirements**: `docs/requirements.md`.
2. **Sizing**: `sizing/budget.py` → `sizing/BUDGET.md`. Wing, tail, stability, glide, power, mass/CG. Update with every change.
3. **CAD**: `cad/airframe.py` (printed body parts → `cad/stl/`), foam templates in `cad/templates/`, layout drawing `cad/plane_v2.png` (all three setups).
4. **Bench**: `docs/bench_test.md`. Weigh everything, CG, servo throws, thrust stand, prop cyclic, failsafe with prop off.
5. **SITL**: ArduPlane SITL for the launch and the whole failsafe chain (`docs/failsafe.md`).
6. **Unpowered hand glides** over long grass, per setup in the order A or B first, then C (V-tail off): CG and trim check, then the glide-down failsafe with the motor off.
7. **Powered flights**: line of sight first, onboard recording; then digital FPV with an observer.

## Safety, all phases
- Prop guard on the bench (`cad/stl/guard.stl`), never in flight.
- Motor starts only after the throw is detected (0.2 s delay), so the prop is clear of the hand. Wear glasses.
- Failsafe: circle → RTL → motor-off glide-down. Geofence 300 m / 120 m.
- Fly only where the open category allows: VLOS, max 120 m, not over people.
