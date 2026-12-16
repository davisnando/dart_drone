# Bench test procedure (v2)

Prop guard fitted, airframe clamped, nobody in the prop plane, battery on a fused lead.

1. **Mass and CG, per setup.** Weigh every part; enter it in `sizing/budget.py`. Clamp the saddle where `sizing/BUDGET.md` §1
   says for the setup, check the CG lands at the listed x, fine-trim with the battery. Mark the saddle position.
2. **Wing panels.** ±10° range each, no play in the spar bushings, servo holds the panel against a hand push, centring repeatability.
3. **Tail plug-in.** Swap V-tail and fin: both seat flat, two screws, no wobble. Trim tabs set equal.
4. **Thrust stand.** Thrust, current and rpm vs throttle. Need ≥ 1.2 N static for the throw; cruise needs ~0.4 N.
5. **Prop cyclic.** Side force vs command at launch thrust.
6. **Failsafe, prop off.** Transmitter off: circle → RTL → glide-down transitions (with GPS fix outside, or in HIL);
   motor stops and parks horizontal; motor does not restart until the link is back.
7. **Launch detection.** Armed, shake gently: motor stays off. Simulated throw: motor starts after 0.2 s.

Then SITL, then unpowered hand glides.
