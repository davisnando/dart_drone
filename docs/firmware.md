# Firmware changes for the dart layout

Base: Nando's ArduPilot fork derived from jyjblrd/single-propeller-drone (monocopter).
This is a design spec; check each point against the fork's code before implementing.

## Actuators
| Axis | Low speed (< ~20 m/s) | High speed |
|---|---|---|
| Pitch (body) | prop cyclic (torque modulation) | prop cyclic + common fin deflection (canard) |
| Yaw (body) | prop cyclic | prop cyclic |
| Roll (about body axis) | not controlled; body spins | differential fin deflection |
| Thrust | mean motor torque | mean motor torque |

- Fins: two servos on two PWM outputs. Mixer: `fin_L = pitch_canard + roll`, `fin_R = pitch_canard - roll`, limited to ±15° (stall).
- Gain-schedule fin gains with airspeed squared (estimate airspeed from GPS/EKF, or from thrust and attitude).
- The cyclic phase must stay referenced to the airframe's attitude while the body spins: the monocopter code already does this from the motor angle sensor plus body attitude.

## Must resolve before tethered flight: gyro range while spinning
- Motor reaction torque ~0.022 N·m on a body with ~4e-5 kg·m² roll inertia: with nothing resisting, it passes 5.5 rev/s (2000 °/s, the usual gyro limit) in about 60 ms.
- At zero airspeed the 40x40 fins can only slow the spin to roughly 50 rev/s (fins as paddles), far past any MEMS gyro range.
- A saturated gyro means the attitude estimate is lost, so the cyclic cannot be phased correctly.
- Options to evaluate on the bench: (a) an IMU with ±4000 °/s range, still too low for steady spin but buys time during launch; (b) a launch that is fast enough for the fins to hold roll right away; (c) estimate the spin from the motor angle sensor and ESC current instead of the gyro; (d) add counter-torque at low speed (rejected so far in requirements).
- The bench spin test (see `docs/bench_test.md`, test 4) measures the real spin rate before any flight.

## Safety logic
- Arming only with the remove-before-flight pin out and the tube-exit switch released; ~0.3 s delayed spin-up.
- Link loss: immediate motor cut (requirements).
- Bench mode: motor and servos disabled unless a bench flag is set from the GCS.
