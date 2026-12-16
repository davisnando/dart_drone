# Bench test procedure (v2)

Prop guard fitted, airframe clamped, nobody in the prop plane, battery on a fused lead.

1. **Mass and CG.** Weigh every part; enter it in `sizing/budget.py`. Balance the plane on the wing spars' line: the CG
   must sit where `sizing/BUDGET.md` says (a few mm behind the pivot line). Slide the battery to trim.
2. **Wing panels.** ±10° range each, no play in the spar bushings, servo holds the panel against a hand push, centring repeatability.
3. **V-tail trim tabs.** Both set equal; mark the setting found in the hand glides.
4. **Thrust stand.** Thrust, current and rpm vs throttle. Need ≥ 1.2 N static for the throw; cruise needs ~0.4 N.
5. **Prop cyclic.** Side force vs command at launch thrust.
6. **Failsafe, prop off.** Transmitter off: circle → RTL → glide-down transitions (with GPS fix outside, or in HIL);
   motor stops and parks horizontal; motor does not restart until the link is back.
7. **Launch detection.** Armed, shake gently: motor stays off. Simulated throw: motor starts after 0.2 s.

Then SITL, then unpowered hand glides.
