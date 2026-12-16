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
- Fixed V-tail ahead of the prop for passive stability; elevators on one servo (pending Nando's choice).
- Swashplateless pusher (5", rigid hinged hub, not folding) for thrust plus pitch/yaw help under power.

## Rules
- Norway / EASA open A1 sub-250 g: operator registration (camera), max 120 m, VLOS (FPV needs an observer).

## Rejected / superseded
- Wingless dart, tube and compressed-air launcher, fold-out fins, motor cut on link loss, dropping the 250 g limit,
  companion computer.
