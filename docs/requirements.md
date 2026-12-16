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
- **Mid-wing, servos inside** (Nando 2026-12-16 21:15): the halves sit against the body sides at centre height, with a
  round root hub like a fin root. Spars pass through side slots into a carriage inside the body holding the bushings and
  two servos on their sides one behind the other, linked to the spar horns by straight pushrods.
- **Wings plug in and pull off** (Nando 21:22, 21:24): a steel D-plug on each wing root goes through the side slot into a
  drum inside the body, held by a magnet; with the wings off the body is flush. For transport and repair; not a
  folding or deploying mechanism.
- **Wing x position adjustable** (Nando 2026-12-16): the carriage slides along the slots (pivot x = 248-292 mm) and
  locks with 2 M2 screws. `sizing/BUDGET.md` gives the position for each setup.
- **Tail plugs in, V-tail on or off** (Nando 2026-12-16): the V-tail, made small (Nando 21:16): 2 x 150 mm, 2.5 dm² or a small fin only, on the
  same two-screw socket. Some vertical fin is always fitted: without it nothing holds yaw with the motor off.
- **Straight, smaller wing** (Nando 2026-12-16 21:09, sweep dropped): 600 mm span, 120/90 mm chord, 6.3 dm², stall ~7.8 m/s.
  Floor for this design: ~5.5 dm² (stall above ~8.5 m/s makes hand launch unreliable). See `sizing/BUDGET.md` §2.
- No elevator (Nando 2026-12-16): pitch from prop cyclic under power and a little from the wing halves; motor-off the
  plane flies on its trim. Sweep was tried and dropped: it does not add pitch authority to all-moving halves.
- Swashplateless pusher (5", rigid hinged hub, not folding) for thrust plus pitch/yaw under power.

## Motor
- Keep the 3505 (Nando 2026-12-16). Estimated 249-253 g: the V-tail setup is now ~3 g OVER the limit and needs a cut (pending Nando's choice). The 250 g limit stays hard: if weighed
  parts come in heavy, cut mass elsewhere; the limit is not relaxed.

## Rules
- Norway / EASA open A1 sub-250 g: operator registration (camera), max 120 m, VLOS (FPV needs an observer).

## Rejected / superseded
- Wingless dart, tube and compressed-air launcher, fold-out fins, motor cut on link loss, dropping the 250 g limit,
  companion computer.
