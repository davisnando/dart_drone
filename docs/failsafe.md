# Failsafe: glide, never an instant motor cut

Replaces the dart's "link loss = motor cut". The plane has real wings and a fixed V-tail, so with the motor
stopped it is a passively stable glider (~8:1, ~1.1 m/s sink at 9 m/s, see `sizing/BUDGET.md`).
Touchdown in the failsafe glide is ~9 m/s, ~10 J, against ~200 J for the dart falling from 120 m.

## State machine (link loss)

| Time since last valid RC frame | Action | Motor |
|---|---|---|
| 0-1.5 s | Hold the last command, wings level | as commanded |
| 1.5 s | **Short failsafe: circle** where it is, holding altitude | on |
| 5 s | **Long failsafe: return to launch** at 40 m (or current height if lower, min 25 m) | on |
| over home | Loiter over home, radius 30 m, for 60 s | on |
| after 60 s, or battery low | **Glide-down**: motor off, prop parked horizontal, wing panels set ~9 m/s on the plane's trim, 20° bank circle over home until touchdown | off |
| link back at any point | Pilot regains control at once (mode switch) | as commanded |

## Other triggers
- **GPS or position estimate lost** (no RTL possible): go straight to glide-down as an attitude-only 20° bank circle,
  so it spirals down near where it was instead of gliding up to ~1 km away wings-level.
- **Battery low**: RTL. **Battery critical**: glide-down from wherever it is.
- **Geofence** (cylinder, radius 300 m, ceiling 120 m legal limit): breach → RTL.
- **Brown-out / FC reset in flight**: servos with no signal hold their last position (check the chosen servos do this,
  not go limp). With the CG at 10% static margin and neutral trims the plane glides by itself.
- The motor never restarts during glide-down unless the pilot regains the link and commands it.

## Setups
The same state machine applies to all three setups (`sizing/BUDGET.md`). With the V-tail off (setup C) the glide relies
on the swept wing's washout and a forward CG for pitch stability and has the least margin: prove C's motor-off glide in
hand glides before enabling glide-down on it.

## Pitch in the glide (no elevator)
With no elevator, the motor-off glide has no strong pitch control: the plane glides at the pitch trim set on the ground
(trim tabs on the V-tail trailing edges) and the wing panels moved together only nudge its speed. So the hand-glide
tests must set that trim for a clean ~9 m/s glide before any powered flight, and it must be re-checked after any CG change.

## Prop park
Before glide-down the FOC ESC stops the motor at a fixed angle with the blades horizontal (it already knows the
angle from the motor angle sensor). That keeps the blades clear of the grass in a belly landing (blade tip 23 mm above
the belly line) and makes the stopped-prop drag predictable.

## Implementation (ArduPlane; check every number against the version used)
- Short failsafe: `FS_SHORT_ACTN` circle, `FS_SHORT_TIMEOUT` 1.5. Long failsafe: `FS_LONG_ACTN` RTL, `FS_LONG_TIMEOUT` 5.
- RTL: `RTL_ALTITUDE` 40 m, loiter radius 30 m. `RTL_AUTOLAND` off.
- Glide-down: a small Lua script (or code in the fork) that, after 60 s of failsafe loiter at home or on battery
  low/critical, forces throttle to zero (`THR_MAX` 0 equivalent), commands the prop park, and keeps LOITER so TECS
  trades height for airspeed. Without a position fix it switches to a fixed-bank attitude mode instead.
- `BATT_FS_LOW_ACT` RTL, `BATT_FS_CRT_ACT` glide-down via the script. Fence: `FENCE_TYPE` circle + max alt, action RTL.
- Prove all of this in ArduPlane SITL first, then on the bench with the prop off, then in unpowered hand glides
  (the glide-down is exactly what a hand glide tests), before any powered flight.
