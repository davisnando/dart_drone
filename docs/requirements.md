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
- Same 46 mm body as the dart (nose camera, battery bay, 40x40 FC/ESC lengthwise).
- Two **all-moving wing halves**, each on its own carbon spar and servo, controlled independently (Nando 2026-12-16).
  Roll from the halves turned opposite ways; lift (and a little pitch) from both together.
- **Wing x position adjustable** (Nando 2026-12-16): the wing sits on a saddle that clamps around the body and slides
  (centre x = 165-295 mm). `sizing/BUDGET.md` gives the clamp position for each setup.
- **Tail plugs in, V-tail on or off** (Nando 2026-12-16): the V-tail (2 x 260 mm, 5.3 dm²) or a small fin only, on the
  same two-screw socket. Some vertical fin is always fitted: without it nothing holds yaw with the motor off.
- **Swept wing version** (Nando 2026-12-16): 800 mm span, 28° LE sweep, 10 dm². Straight 760 mm wing kept as setup A.
- No elevator (Nando 2026-12-16): pitch from prop cyclic under power and a little from the wing halves; motor-off the
  plane flies on its trim. Note: sweep does not add pitch authority to all-moving halves (see BUDGET.md §2).
- Swashplateless pusher (5", rigid hinged hub, not folding) for thrust plus pitch/yaw under power.

## Motor
- Keep the 3505 (Nando 2026-12-16). Estimated 242-248 g depending on setup. The 250 g limit stays hard: if weighed
  parts come in heavy, cut mass elsewhere; the limit is not relaxed.

## Rules
- Norway / EASA open A1 sub-250 g: operator registration (camera), max 120 m, VLOS (FPV needs an observer).

## Rejected / superseded
- Wingless dart, tube and compressed-air launcher, fold-out fins, motor cut on link loss, dropping the 250 g limit,
  companion computer.
