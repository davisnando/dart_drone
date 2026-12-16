# Bench test procedure: step 2

Prop guard fitted, airframe clamped, nobody in the prop plane, battery on a fused lead.

1. **Mass and CG.** Weigh every part; update `sizing/budget.py`. Balance the assembled body on a knife edge; compare with the predicted CG.
2. **Fins.** Range ±15°, no binding, centring repeatability; servo current at stall.
3. **Interlock and failsafe.** Pin in: no arming. Pin out, tube switch held: no arming. Release: motor starts after ~0.3 s. Switch off the transmitter: motor stops at once.
4. **Spin test (critical).** Hang the body nose-up from a swivel on a string, guard fitted. Ramp the throttle to hover thrust in small steps. Log gyro rate, motor angle and current. Record how fast the body spins and whether the gyro saturates.
5. **Thrust stand.** Mount on a load cell. Log thrust, current and rpm vs throttle. Compare with `sizing/BUDGET.md` (hover thrust ~2.5 N for a 250 g airframe).
6. **Cyclic authority.** On a 2-axis gimbal or a tether, command pitch/yaw cyclic; measure the side force or moment vs command.

Go to tethered tests (step 3) only once 3, 4 and 5 pass.
