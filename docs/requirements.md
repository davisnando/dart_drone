# Requirements v2: hand-launched camera plane (2026-12-16, Nando)

Supersedes the wingless tube-launched dart (v1). Reason for the change: a tube launch, fold-out surfaces, a heavier
body and a motor cut on link loss together put the dart too close to a loitering munition, so that design is stopped.
v2 is a conventional small camera plane.

## Hard boundaries (what keeps it a camera plane)
- Real wings that carry the aircraft and let it glide at normal model speeds (stall ~7 m/s, glide ~8:1).
- Link loss → circle, return to launch, then motor-off glide-down. Never an instant motor cut.
- Hand launch only. No tube, no folding parts, no companion computer.
- All-up mass under 250 g. Camera platform only: no payload release, no target homing or impact guidance.

## Airframe
- Same 46 mm body as the dart (nose camera, battery bay, 40x40 FC/ESC lengthwise), plus:
- Two **all-moving wing panels** on a rotating axis (Nando 2026-12-16): each panel pivots on its own carbon spar at
  25% chord, driven by its own servo. Span 760 mm, 8.6 dm², 3 mm Depron. Roll + lift control.
- Wings sit at the CG (not at the nose): a wing at the front with no tail cannot glide with the motor off.
- Fixed V-tail (2 x 260 mm panels, 5.3 dm²) ahead of the prop for passive stability, sized large enough that the wing can sit 13 mm ahead of the CG so both halves together give real pitch; no elevator (Nando 2026-12-16): pitch from prop cyclic under power and the wing panels; in the motor-off glide the plane flies on its trim (ground-adjustable trim tabs on the V-tail), with the panels setting speed.
- Swashplateless pusher (5", rigid hinged hub, not folding) for thrust plus pitch/yaw help under power.

## Motor
- Keep the 3505 (Nando 2026-12-16, over a ~27 g motor). Estimated 249 g with ~1 g margin and the battery pushed into the
  nose for CG. The 250 g limit stays hard: if the weighed parts come in heavy, cut mass elsewhere (lighter pack, thinner
  prints, no GPS-less extras) or revisit the motor; the limit is not relaxed.

## Rules
- Norway / EASA open A1 sub-250 g: operator registration (camera), max 120 m, VLOS (FPV needs an observer).

## Rejected / superseded
- Wingless dart, tube and compressed-air launcher, fold-out fins, motor cut on link loss, dropping the 250 g limit,
  companion computer.
