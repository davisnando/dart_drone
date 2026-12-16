# Firmware for the winged layout

Base changes from the monocopter fork (ArduCopter-derived) to **ArduPlane**: a winged aircraft needs ArduPlane's
airspeed/energy control (TECS), launch detection, RTL and glide failsafes. Port the swashplateless output from
Nando's fork (derived from jyjblrd/single-propeller-drone) into ArduPlane as a custom output.
This is a design spec; check each point against the code before implementing.

## Actuators
| Axis | Main control | Extra under power |
|---|---|---|
| Roll | wing panels differential (flaperon "aileron" part) | none needed: panels beat motor torque 10x+ |
| Pitch | prop cyclic (strong at launch thrust, weak in cruise) + wing panels together (mostly change lift) | |
| Yaw | fixed fin area (passive), coordinated by roll | prop cyclic |
| Lift / speed | wing panels together (flaperon "flap" part) for launch and landing | |
| Thrust | mean motor torque | |

- Wing panels: ArduPlane flaperons (`SERVOn_FUNCTION` Flaperon left/right). Each panel is all-moving on its own
  spar, so limit the panels to ±10° total (aileron + flap) to stay below the stall.
- No elevator (Nando 2026-12-16). Route ArduPlane's elevator output to the prop cyclic (pitch) and mix a share into the flaperon "flap" part; expect slow pitch response in cruise and tune TECS gently. Motor-off: the plane flies on its V-tail trim.
- Prop cyclic: take ArduPlane's rudder output (yaw) and the elevator output (pitch), and send them to the
  FOC ESC as cyclic amplitude/phase, as the monocopter fork does. Cyclic phase is referenced to the body; the body no
  longer spins, so the gyro saturation problem of the dart is gone.
- Gain-schedule cyclic with thrust (it scales with thrust) and fade it out below ~20% throttle.

## Launch (hand throw)
- Arm on the ground, motor stays stopped. `TKOFF_THR_MINACC` ~15 m/s² (throw detection), `TKOFF_THR_DELAY` 2 (0.2 s):
  the motor only starts after the plane has left the hand and the prop has moved away from it.
- Takeoff climb ~15° pitch, full throttle until 20 m, prop cyclic helps hold attitude at low speed.

## Failsafe
See `docs/failsafe.md`: circle, RTL, then motor-off glide-down. No instant motor cut.

## Bench mode
Motor and servos disabled unless a bench flag is set from the GCS.

## Off-the-shelf default (Matek F405-miniTE, plain ESC)
Stock ArduPlane, no custom code. Outputs: wing half L and R as `SERVOn_FUNCTION` 4 (aileron) each, reversed as needed,
so they move opposite for roll; V-tail as 79/80 (VTail left/right) for pitch and yaw; motor as 70 (throttle).
Collective lift from both wing halves is not used for pitch (the pivot sits at the CG). Failsafe settings unchanged
(see `docs/failsafe.md`); in the glide-down the ESC just stops the motor (no parked-prop control without FOC).

## Option "moteus" (cyclic without a custom board)
Reference: github.com/jyjblrd/single-propeller-drone (single-prop drone) uses an ArduPilot fork as FC and a moteus
fork as motor controller. Here: Matek H743-MINI V3 runs ArduPlane and talks to the moteus-c1 over CAN-FD; the moteus
runs FOC from an external AS5047P encoder and adds the per-revolution torque modulation (cyclic) commanded by the FC.
Status: the cyclic lives in those forks; their code was not reviewed in this project yet, so treat it as unproven.
Check before buying: the moteus-c1 minimum input is 10 V. A 3S pack under load late in the flight sits near that;
set the battery failsafe (and RTL/glide) at 10.8 V under load, or move to 4S.
