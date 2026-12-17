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
  round root hub like a fin root. A pivot frame glued inside the wing section holds the bushings for both half-shafts
  and two servos on their sides one behind the other, linked to horns on the 20 mm discs by straight pushrods.
- **Wings bolt on with 2 screws** (Nando 2026-12-16, rocket-fin style): each side of the wing section has a 20 mm disc
  set flush in the body wall, turning with the half-shaft. The wing root hub sits on the disc and is held by 2 M2 x 12
  screws into heat-set inserts. With the wings off the body is flush. For transport and repair; not a folding or
  deploying mechanism.
- **Wing x position adjustable** (Nando 2026-12-16): spacer rings (10, 10, 20 mm) go in front of or behind the 80 mm
  wing section, so the pivot sits at x = 245-285 mm in 10 mm steps. `sizing/BUDGET.md` gives the position for each
  setup; fine trim with the battery.
- **Tail plugs in, V-tail on or off** (Nando 2026-12-16): the V-tail, made small (Nando 21:16): 2 x 150 mm, 2.5 dm² or a small fin only, on the
  same two-screw socket. Some vertical fin is always fitted: without it nothing holds yaw with the motor off.
- **Straight, smaller wing** (Nando 2026-12-16 21:09, sweep dropped): 600 mm span, 120/90 mm chord, 6.3 dm², stall ~7.8 m/s.
  Floor for this design: ~5.5 dm² (stall above ~8.5 m/s makes hand launch unreliable). See `sizing/BUDGET.md` §2.
- No elevator (Nando 2026-12-16): pitch from prop cyclic under power and a little from the wing halves; motor-off the
  plane flies on its trim. Sweep was tried and dropped: it does not add pitch authority to all-moving halves.
- **Proper airfoils and faired roots** (Nando 2026-12-16 21:36-21:38): wing NACA 3409 (setup A) or a 9% reflex section
  (setup B), V-tail and fin NACA 0008, all hot-wire cut EPS cores. Each wing root fairing lofts from a fat section
  covering the 20 mm disc into the airfoil over 14 mm; the tail surfaces have the same faired sockets on the mount.
- **Smaller plane** (Nando 2026-12-16 22:12): span 520 mm (110/80 chord, 4.9 dm², stall ~8.2 m/s), body 400 mm
  (was 450), V-tail 2 x 120 mm (80/55 chord). 520 mm is the floor: below it stall passes ~8.5 m/s and hand launch
  and the failsafe glide get unreliable. Fin-only setup B stalls ~9.1 m/s at this size: V-tail setup A preferred.
- **Smaller motor, smaller plane** (Nando 2026-12-16 22:46): 2205-class motor (~28 g) replaces the 3505. Span 480 mm
  (100/75 chord, 4.2 dm²), body 370 mm, V-tail 2 x 110 mm (62/45 chord). ~209 g, stall ~8.5 m/s: this is the floor;
  smaller raises stall past what a hand launch and the failsafe glide handle. Fin-only setup B (stall ~9.4 m/s) is
  below the floor at this size: fly setup A.
- **Short body** (Nando 2026-12-17 00:08, "30 ish cm"): body 370 -> 310 mm (nose 50, battery 50, electronics 50,
  2 x 10 mm spacers, wing section 80, tail 60), prop at 328, span stays 480 mm (a 30 cm span would stall ~13 m/s).
  ESC moved on top of the ruddervator servos; V-tail kept, V_h 0.18. ~222 g, stall 8.8 m/s, ~17 min est on 3S 450.
  Wing pivot x 190-210 (only 20 mm adjustment left).
- **Tail on the body** (Nando 2026-12-17 08:37, V-tail ends floated by the motor): tail section 70 mm, body 320 mm,
  20 mm cone; V-tail roots 48 mm chord end where the cone starts (2 x 137 mm, 48/38 chord, same area), fin 48/34 x 90;
  prop at 338, ~38 mm behind the tail. ~222 g, static margin back on target (8%).
- **Off-the-shelf electronics by default** (Nando 2026-12-16 23:02: the custom board costs too much to make; keep it
  as an option): Matek F405-miniTE + 30 A ESC. A plain ESC can't make swashplateless cyclic, so the V-tail gets
  ruddervators (30% chord, 2 servos in the tail): pitch/yaw from the V-tail, roll from the wing halves. The custom FOC
  board stays a drop-in option (`ELECTRONICS = "custom"`): fixed V-tail, cyclic for pitch/yaw. Fin-only setup B needs
  the custom board (no pitch control otherwise).
- **Third option "moteus"** (Nando 23:21, after jyjblrd/single-propeller-drone): off-the-shelf cyclic with a Matek
  H743-MINI V3 (CAN) + mjbots moteus-c1 + AS5047P encoder; fixed V-tail; ~215 g. Mind the moteus 10 V minimum on 3S.
- Swashplateless pusher (custom option) (5", rigid hinged hub, not folding) for thrust plus pitch/yaw under power.

## Motor
- Motor: was the 3505 (Nando 19:09); changed to a 2205 class at 22:46. With a 3S 450 mAh pack (Nando 00:03, Dec 17) and off-the-shelf electronics: ~222 g (V-tail) / ~220 g (fin only), ~17 min (est), with the 320 mm body. The 250 g limit stays hard: if weighed
  parts come in heavy, cut mass elsewhere; the limit is not relaxed.

## Rules
- Norway / EASA open A1 sub-250 g: operator registration (camera), max 120 m, VLOS (FPV needs an observer).

## Rejected / superseded
- Wingless dart, tube and compressed-air launcher, fold-out fins, motor cut on link loss, dropping the 250 g limit,
  companion computer.
