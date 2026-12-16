#!/usr/bin/env python3
"""Mass, CG, aero and power budget for the hand-launched camera plane.

Same 46 mm body as the dart, now with real wings: two all-moving wing panels on
pivot spars (each panel rotates on its own spar, driven by its own servo) and a
small fixed V-tail ahead of the swashplateless pusher prop.

Single source of truth for sizing. Edit the numbers below, then run
`python3 sizing/budget.py` to regenerate sizing/BUDGET.md.

Every number carries a source label:
  spec  = from a datasheet
  est   = estimated from similar parts / textbook values
  guess = placeholder until measured; replace with a scale reading or a test
"""
import math
from pathlib import Path

# ---------------------------------------------------------------- environment
RHO = 1.225          # kg/m^3, sea level ISA (Norwegian winter air is denser: helps)
G = 9.81
NU = 1.46e-5         # m^2/s kinematic viscosity of air
MASS_LIMIT = 250     # g, EASA open A1 / sub-250 g class (hard limit)

# ---------------------------------------------------------------- geometry (mm, x from nose tip)
BODY_OD = 46.0       # same body as the dart (decided: "same airframe with wings")
NOSE_END, BATT_END, ELEC_END, WING_END, EXT_END, TAIL_END = 75, 150, 200, 245, 320, 450
PROP_X = 473         # prop plane, 23 mm behind the motor face

# wing: two all-moving panels, straight leading edge sweep 0, taper to the tip
SPAN = 760.0         # tip to tip incl. the body (sized for ~30 g/dm², see table)
ROOT_C = 130.0       # chord at the body side
TIP_C = 95.0
PIVOT_FRAC = 0.25    # pivot spar at 25% chord = near the panel's aerodynamic centre
SPAR_X_OFFSET = 7.0  # the two spars cross the body side by side, +-7 mm from the wing station
CLMAX = 1.0          # est: 5% cambered thin plate at Re ~60-80k (0.9-1.1 measured in literature)
CL_ALPHA_2D = 5.5    # 1/rad, est for a thin cambered plate at low Re
E_OSW = 0.75         # Oswald efficiency, est (stubby body, low Re)
WING_DMAX = 10.0     # deg, usable panel rotation each way before stall (est)

# V-tail: two fixed panels at TAIL_DIHEDRAL, with optional coupled elevators (see ELEVATOR)
VT_ROOT_LE = 335.0   # root leading edge station, just behind the wing root trailing edge
VT_ROOT_C, VT_TIP_C, VT_SPAN = 115.0, 90.0, 260.0  # per panel, span measured along the panel
TAIL_DIHEDRAL = 35.0 # deg from horizontal, from atan(sqrt(Sv/Sh)) below
TAIL_CLA = 3.0       # 1/rad, low aspect ratio panel (est)
ETA_T = 0.9          # tail dynamic pressure ratio (est; prop wash raises it under power)
ELEVATOR = False      # Nando 2026-12-16: no elevator; pitch from prop cyclic + wing panels
ELEV_TAU = 0.5       # flap effectiveness for a ~35% chord elevator (est)

# drag build-up (est)
CF_BODY, CF_WING = 0.009, 0.012
CD_EXTRA_AREA = 0.0008   # m^2 of extra drag area: camera face, antennas, stopped prop, gaps (guess)

# propulsion
ETA_PROP_CRUISE = 0.55   # 5" prop at 10 m/s, low advance ratio (est)
ETA_DRIVE = 0.80         # motor + FOC ESC (guess)
USABLE = 0.75            # usable battery energy fraction (est)
MANEUVER = 1.3           # average power / level cruise power (climbs, turns, wind) (guess)

# ---------------------------------------------------------------- derived geometry
S = SPAN * (ROOT_C + TIP_C) / 2 * 1e-6                     # reference area, panels extended through the body, m^2
TAPER = TIP_C / ROOT_C
MAC = 2 / 3 * ROOT_C * (1 + TAPER + TAPER**2) / (1 + TAPER) # mm
Y_MAC = SPAN / 6 * (1 + 2 * TAPER) / (1 + TAPER)            # spanwise station of the MAC, mm
AR = SPAN**2 / (S * 1e6)
CL_ALPHA = CL_ALPHA_2D / (1 + CL_ALPHA_2D / (math.pi * E_OSW * AR))  # finite wing, 1/rad
K_IND = 1 / (math.pi * E_OSW * AR)

VT_AREA_EACH = VT_SPAN * (VT_ROOT_C + VT_TIP_C) / 2 * 1e-6
VT_AREA = 2 * VT_AREA_EACH
SH = VT_AREA * math.cos(math.radians(TAIL_DIHEDRAL)) ** 2   # effective horizontal area (V-tail rule)
SV = VT_AREA * math.sin(math.radians(TAIL_DIHEDRAL)) ** 2   # effective vertical area
VT_MAC = 2 / 3 * VT_ROOT_C * (1 + (VT_TIP_C / VT_ROOT_C) + (VT_TIP_C / VT_ROOT_C) ** 2) / (1 + VT_TIP_C / VT_ROOT_C)
X_AC_TAIL = VT_ROOT_LE + 0.25 * VT_MAC + 5                   # +5 mm for the swept leading edge (est)

# ---------------------------------------------------------------- parts
# x of the wing parts is set from WING_X, which the script places for the target static margin.
WING_X = (ELEC_END + WING_END) / 2      # wing pivot station (mm); centre of the wing section
BATT_X_RANGE = (60, BATT_END - 31)  # pack centre slides from the nose (front at x=29, ID 39 mm > 35 mm pack diagonal) to the bay rear

MOTORS = {"3505": 45.0, "2205-class (~27 g)": 27.0}   # est masses incl. short leads
MOTOR = "3505"   # Nando's part; see the motor note in BUDGET.md

# (name, mass g, x mm or a tag, source, note)
PARTS = [
    ("Camera + VTX: DJI O4 Air Unit", 9.2, 15, "spec", "8.2 g, 9.2 g with lens mount"),
    ("VTX antenna", 1.0, 40, "est", ""),
    ("Nose (CAD, PLA, no servo cradle now)", None, "cad:nose", "est", "cad/mass_report.md"),
    ("Battery 3S 450 mAh LiPo + leads", 38.0, "batt", "est", "typical 3S 450 is 36-40 g; slides in the bay to set CG"),
    ("Battery bay + hatch (CAD, LW-PLA)", None, "cad:battery_bay+hatch_cover", "est", ""),
    ("Wing section with spar bushings (CAD)", None, "cad:wing_section", "est", ""),
    ("Wing servos x2 (5 g class, >=1.5 kg·cm, metal gear)", 10.0, "wing", "est", "e.g. 5 g digital MG micro"),
    ("Wing spars x2, CF tube 4x2 mm x 300 mm", 8.8, "wing", "est", "14.6 g/m"),
    ("Wing panels x2, 3 mm Depron, tape LE/TE", 12.5, "wing", "est", f"{S*100:.0f} dm²... see wing table"),
    ("Panel root horns + spar clamps (CAD)", None, "cad:wing_root_horn", "est", "2 printed horns"),
    ("FC + FOC ESC board 40x40", 12.0, (BATT_END + ELEC_END) / 2, "guess", "weigh Nando's board"),
    ("ELRS receiver + antenna", 2.0, 200, "est", ""),
    ("GPS M10 mini (needed for return-to-launch)", 5.0, 205, "est", "mount on top, away from the VTX"),
    ("Electronics bay (CAD, LW-PLA)", None, "cad:electronics_bay", "est", ""),
    ("Tail extension (CAD, LW-PLA)", None, "cad:tail_extension", "est", "new: lengthens the tail arm"),
    ("Tail + V-tail sockets (CAD, LW-PLA)", None, "cad:tail", "est", ""),
    ("Motor plate, 1.5 mm CF", 2.0, TAIL_END - 1, "est", "glued to the tail face"),
    ("V-tail panels x2, 3 mm Depron", 2 * VT_AREA_EACH * 100 * 0.99 + 1.0, X_AC_TAIL, "est", "0.99 g/dm² + glue"),
    ("Wiring, connectors, screws", 12.0, 200, "guess", "longer motor leads than the dart"),
    ("Motor angle sensor board", 2.0, TAIL_END - 8, "guess", ""),
    ("Motor " + MOTOR, MOTORS[MOTOR], TAIL_END + 6, "est", "mass and KV TBC; the single biggest mass item"),
    ("Prop 5in on the hinged swashplateless hub (rigid, not folding)", 6.0, PROP_X, "guess", ""),
]
ELEVATOR_PARTS = [
    ("Elevator servo (4 g) + 2 pushrods in PTFE tubes + hinges", 6.5, WING_X + 5, "est", "servo in the wing section, rods to both V-tail elevators"),
]

CAD_REPORT = Path(__file__).resolve().parent.parent / "cad" / "mass_report.md"


def cad_masses():
    """Read part masses and CGs from cad/mass_report.md (written by cad/airframe.py)."""
    out = {}
    for line in CAD_REPORT.read_text().splitlines():
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) == 6 and cells[0] and cells[0][0].islower():
            try:
                out[cells[0]] = (float(cells[4]), float(cells[5]))
            except ValueError:
                pass
    return out


def resolve_parts(wing_x, batt_x):
    cad = cad_masses()
    rows = []
    for name, m, x, src, note in PARTS + (ELEVATOR_PARTS if ELEVATOR else []):
        if isinstance(x, str) and x.startswith("cad:"):
            keys = x[4:].split("+")
            m = sum(cad[k][0] for k in keys)
            xs = sum(cad[k][0] * cad[k][1] for k in keys) / m
            if keys[0] in ("wing_section", "wing_root_horn"):
                xs = wing_x
            x = xs
        elif x == "wing":
            x = wing_x
        elif x == "batt":
            x = batt_x
        rows.append((name, m, x, src, note))
    return rows


def totals(rows):
    m = sum(r[1] for r in rows)
    return m, sum(r[1] * r[2] for r in rows) / m


def x_ac_wing(wing_x):
    return wing_x  # pivot at 25% chord ~ panel aerodynamic centre (straight LE, small sweep of the 1/4-chord line)


def neutral_point(wing_x):
    """Stick-fixed neutral point (mm). Tail term + destabilising body term."""
    lt = X_AC_TAIL - x_ac_wing(wing_x)
    deda = 2 * CL_ALPHA / (math.pi * AR)
    vh = SH * lt / (S * MAC)
    tail = ETA_T * (TAIL_CLA / CL_ALPHA) * (1 - deda) * vh          # in MAC
    # body: Gilruth/Raymer, K_f ~ 0.012/deg for a body with the wing near 40% length
    body_len = PROP_X
    cma_f = 0.012 * (BODY_OD / 1000) ** 2 * (body_len / 1000) / ((MAC / 1000) * S)  # per deg
    body = cma_f / (CL_ALPHA / 57.3)
    return x_ac_wing(wing_x) + (tail - body) * MAC, vh, lt, tail, body


def solve_layout(target_sm):
    """Find the battery position for the target static margin with the wing at WING_X."""
    np_x = neutral_point(WING_X)[0]
    target_cg = np_x - target_sm * MAC
    lo, hi = BATT_X_RANGE
    best = None
    for i in range(201):
        bx = lo + (hi - lo) * i / 200
        _, cg = totals(resolve_parts(WING_X, bx))
        if best is None or abs(cg - target_cg) < abs(best[1] - target_cg):
            best = (bx, cg)
    return best[0], best[1], np_x


def drag_polar():
    s_wet_body = math.pi * BODY_OD / 1000 * PROP_X / 1000 * 0.9
    s_wet_wing = 2 * (S - BODY_OD / 1000 * ROOT_C / 1000) * 1.02
    s_wet_tail = 2 * VT_AREA * 1.02
    cd0 = (1.2 * CF_BODY * s_wet_body + CF_WING * (s_wet_wing + s_wet_tail) + CD_EXTRA_AREA) / S
    return cd0


def level(mass_g, v, cd0):
    W = mass_g / 1000 * G
    q = 0.5 * RHO * v**2
    cl = W / (q * S)
    cd = cd0 + K_IND * cl**2
    return cl, cd, cl / cd, q * S * cd


def main():
    SM_TARGET = 0.08   # a bit lower than usual so the wing pivots sit further ahead of the CG (more pitch from the wings)
    batt_x, cg, np_x = solve_layout(SM_TARGET)
    rows = resolve_parts(WING_X, batt_x)
    total, cg = totals(rows)
    np_x, vh, lt, tail_term, body_term = neutral_point(WING_X)
    sm = (np_x - cg) / MAC
    W = total / 1000 * G
    cd0 = drag_polar()
    vs = math.sqrt(2 * W / (RHO * S * CLMAX))
    vv = SV * (lt / 1000) / (S * SPAN / 1000)

    out = []
    w = out.append
    w("# Mass, CG, aero and power budget: hand-launched camera plane\n")
    w("Generated by `sizing/budget.py`. Edit the script, not this file.\n")
    w("Source labels: **spec** = datasheet, **est** = estimated / textbook, **guess** = placeholder until weighed or tested.\n")
    w("Layout: same 46 mm body as the dart, now with two all-moving wing panels at the CG (each on its own pivot spar "
      "and servo), a 60 mm tail extension, and a fixed V-tail ahead of the swashplateless pusher prop. "
      "No tube, no folding parts, no companion computer.\n")

    # --------------------------------------------------- wing
    w("## 1. Wing sizing\n")
    w(f"Target: wing loading ≈ 30 g/dm² (typical small FPV plane: 20-35 g/dm²) so the plane can be hand-launched "
      f"at a jog, stalls well below a throw speed of ~10 m/s and glides at normal model speeds.\n")
    w("| Quantity | Value | How |")
    w("|---|---:|---|")
    w(f"| Span (tip to tip) | {SPAN:.0f} mm | chosen |")
    w(f"| Root / tip chord | {ROOT_C:.0f} / {TIP_C:.0f} mm | chosen |")
    w(f"| Wing area S | {S*100:.2f} dm² | b·(c_r+c_t)/2 |")
    w(f"| Aspect ratio | {AR:.1f} | b²/S |")
    w(f"| Mean aero chord | {MAC:.0f} mm | ⅔·c_r·(1+λ+λ²)/(1+λ) |")
    w(f"| Wing loading | {total/(S*100):.1f} g/dm² | m/S |")
    w(f"| Lift slope | {CL_ALPHA:.2f} /rad | a₀/(1+a₀/(π e AR)), a₀ = {CL_ALPHA_2D} (est) |")
    w(f"| CL max | {CLMAX} | est, 5% cambered thin plate, Re ≈ {MAC/1000*9/NU/1000:.0f}k at 9 m/s |")
    w(f"| **Stall speed** | **{vs:.1f} m/s ({vs*3.6:.0f} km/h)** | √(2W/(ρ S CL_max)) |")
    w(f"| Hand-launch speed needed (1.3 V_s) | {1.3*vs:.1f} m/s | a firm overhand throw is 8-12 m/s |\n")
    w(f"Wing panel construction: 3 mm Depron with a ~5% camber bent in, packing tape on the leading edge, "
      f"each panel glued to its own 4x2 mm carbon tube spar at {PIVOT_FRAC*100:.0f}% chord. The spar passes through two "
      f"bushings in the wing section of the body and carries the panel's whole lift into the body; the servo turns the spar "
      f"through a printed horn. Spar check at 4 g: root moment ≈ {4*W/2*(Y_MAC-BODY_OD/2)/1000:.2f} N·m, "
      f"stress ≈ {4*W/2*(Y_MAC-BODY_OD/2)*2/(math.pi/64*(4**4-2**4)):.0f} MPa vs ~600 MPa for pultruded carbon tube "
      f"(factor ~{600/(4*W/2*(Y_MAC-BODY_OD/2)*2/(math.pi/64*(4**4-2**4))):.0f}).\n")

    # --------------------------------------------------- tail
    w("## 2. Tail sizing and stability\n")
    w("A wing at the front with no tail (the old fin layout scaled up) would be unstable in pitch and could not glide "
      "with the motor off, because the prop cyclic is then gone. So the wings sit at the CG and a small fixed V-tail "
      "gives passive pitch and yaw stability; that is what makes the motor-off glide failsafe possible.\n")
    w("| Quantity | Value | How |")
    w("|---|---:|---|")
    w(f"| V-tail panels | 2 × {VT_SPAN:.0f} mm span, {VT_ROOT_C:.0f}/{VT_TIP_C:.0f} mm chord, {TAIL_DIHEDRAL:.0f}° up | chosen |")
    w(f"| Total V-tail area | {VT_AREA*100:.2f} dm² | |")
    w(f"| Effective horizontal / vertical area | {SH*100:.2f} / {SV*100:.2f} dm² | S·cos²Γ, S·sin²Γ |")
    w(f"| Tail arm (wing AC to tail AC) | {lt:.0f} mm | wing at x = {WING_X:.0f}, tail AC at x = {X_AC_TAIL:.0f} |")
    w(f"| Horizontal tail volume V_h | {vh:.2f} | S_h·l_t/(S·MAC); usual 0.35-0.5 |")
    w(f"| Vertical tail volume V_v | {vv:.3f} | S_v·l_t/(S·b); usual 0.02-0.04 |")
    w(f"| Neutral point | x = {np_x:.0f} mm | wing AC + MAC·(η·a_t/a·(1-dε/dα)·V_h − body) = +{tail_term:.2f} − {body_term:.2f} MAC |")
    w(f"| **CG** | **x = {cg:.0f} mm** | battery centre at x = {batt_x:.0f} mm in its bay |")
    w(f"| **Static margin** | **{sm*100:.0f}% MAC** | target {SM_TARGET*100:.0f}% (5-15% is normal) |\n")
    w("The tail arm is short because the prop must sit behind the tail, so the tail extension and a fairly large V-tail are needed.\n")

    # --------------------------------------------------- pitch control
    w("## 3. Control authority\n")
    v = 10.0
    q = 0.5 * RHO * v**2
    d = (cg - x_ac_wing(WING_X)) / 1000
    m_wing = CL_ALPHA * q * S * d * math.radians(5)
    m_elev = TAIL_CLA * ELEV_TAU * ETA_T * q * SH * lt / 1000 * math.radians(15)
    _, _, ld10, D10 = level(total, v, cd0)
    m_tvc = D10 * math.sin(math.radians(10)) * (PROP_X - cg) / 1000
    m_tvc_full = 4.0 * math.sin(math.radians(10)) * (PROP_X - cg) / 1000
    y_c = (BODY_OD / 2 + (SPAN / 2 - BODY_OD / 2) * 0.45) / 1000
    m_roll = 2 * CL_ALPHA * q * (S / 2) * y_c * math.radians(3) * 0.5
    q_motor = (D10 * v / ETA_PROP_CRUISE) / (2 * math.pi * 12000 / 60)
    w(f"Pitching moments at {v:.0f} m/s cruise (q = {q:.0f} Pa):\n")
    w("| Control | Moment | Note |")
    w("|---|---:|---|")
    w(f"| Wing panels together, ±5° | {m_wing*1000:.1f} mN·m | the wing pivots sit {d*1000:.0f} mm ahead of the CG: both halves together pitch the plane and change lift at the same time |")
    w(f"| Elevator on both V-tail panels, ±15° | {m_elev*1000:.0f} mN·m | needs 1 servo; works with the motor off |")
    w(f"| Prop cyclic at cruise thrust ({D10:.2f} N), 10° tilt | {m_tvc*1000:.1f} mN·m | thrust is only ~1/7 of weight in cruise, so cyclic is weak in flight |")
    w(f"| Prop cyclic at launch thrust (~4 N), 10° tilt | {m_tvc_full*1000:.0f} mN·m | strong during the launch climb only; zero with the motor off |")
    w(f"| Roll: panels differential, ±3° | {m_roll*1000:.0f} mN·m | vs motor torque ≈ {q_motor*1000:.1f} mN·m in cruise and ~25 mN·m at full power |\n")
    w("Takeaways:\n")
    w("- **Roll is solved.** Differential wing panels beat the motor torque many times over at any flying speed, so the body no longer spins and the gyro saturation problem of the dart is gone.")
    w("- **Pitch in the motor-off glide is the weak spot.** The prop cyclic disappears when the motor stops, and the pivoting wings at the CG give little pitch moment. "
      "A plane with a fixed tail is still passively stable and will glide trimmed, and the panels can adjust its speed, but it cannot pull up firmly. "
      f"One elevator servo (+{ELEVATOR_PARTS[0][1]:.1f} g) driving both V-tail elevators fixes this. Budget below {'includes' if ELEVATOR else 'excludes'} it.")
    w("- **Yaw** comes from the fixed fin area (passive) plus prop cyclic under power. Turns are banked turns on the wing panels, as on any 2-channel plane.\n")

    # --------------------------------------------------- glide
    w("## 4. Glide (motor off) and cruise power\n")
    w(f"Drag build-up (est): CD0 = {cd0:.3f} (body, wing, tail skin friction at low Re + camera/antennas/stopped prop {CD_EXTRA_AREA*1e4:.0f} cm²); "
      f"induced factor k = 1/(π e AR) = {K_IND:.3f}.\n")
    w("| Airspeed | CL | L/D | Sink, motor off | Glide from 120 m | Level-flight electrical power |")
    w("|---|---:|---:|---:|---:|---:|")
    for v in [8, 9, 10, 12, 15]:
        cl, cd, ld, D = level(total, v, cd0)
        if cl > CLMAX:
            continue
        sink = v / ld
        p = D * v / (ETA_PROP_CRUISE * ETA_DRIVE)
        w(f"| {v} m/s | {cl:.2f} | {ld:.1f} | {sink:.2f} m/s | {120/sink:.0f} s, {120*ld:.0f} m | {p:.1f} W |")
    v_bg = math.sqrt(2 * W / (RHO * S * math.sqrt(cd0 / K_IND)))
    w(f"\nBest L/D ≈ {1/(2*math.sqrt(cd0*K_IND)):.1f} at ~{v_bg:.1f} m/s (theory); fly the glide failsafe at ~9 m/s, "
      f"1.3-1.4 × stall, for margin in gusts.\n")
    cl, cd, ld, D = level(total, 10, cd0)
    p_avg = D * 10 / (ETA_PROP_CRUISE * ETA_DRIVE) * MANEUVER
    e_wh = 11.1 * 0.45 * USABLE
    w(f"**Flight time** on a 3S 450 mAh LiPo ({e_wh:.1f} Wh usable): ~{p_avg:.0f} W average → **~{e_wh/p_avg*60:.0f} min** "
      f"(guess-heavy; the dart got ~6 min ideal hover from a heavier pack). Wings cut the power needed by roughly 5-8×.\n")
    w(f"Hand launch thrust: aim for static thrust ≥ 0.5 × weight ({0.5*W:.1f} N). A 3505 on a 5\" prop gives several newtons, "
      "so the motor is far bigger than this plane needs; see the mass note below.\n")

    # --------------------------------------------------- failsafe energy
    w("## 5. Failsafe: glide instead of a motor cut\n")
    w("| Case | Impact speed | Energy |")
    w("|---|---:|---:|")
    m = total / 1000
    for label, vv_ in [("Glide failsafe touchdown, circling at 9 m/s", 9.0), ("Normal landing, flared, ~7 m/s", 7.0)]:
        w(f"| {label} | {vv_:.0f} m/s | {0.5*m*vv_**2:.0f} J |")
    w("| Old dart: motor cut at 120 m, end-first | ~43 m/s | ~200 J |\n")
    w("A glide touchdown carries ~20× less energy than the dart's motor-cut drop from altitude. Behaviour is specified in `docs/failsafe.md`.\n")

    # --------------------------------------------------- mass table
    w("## 6. Mass and CG\n")
    w("| Part | Mass (g) | x from nose (mm) | Source | Note |")
    w("|---|---:|---:|---|---|")
    for name, mm, x, src, note in rows:
        if "see wing table" in note:
            note = ""
        w(f"| {name} | {mm:.1f} | {x:.0f} | {src} | {note} |")
    w(f"| **Total** | **{total:.1f}** | **CG {cg:.0f}** | | |\n")
    margin = MASS_LIMIT - total
    guess = sum(r[1] for r in rows if r[3] == "guess")
    w(f"- Margin to {MASS_LIMIT} g: **{margin:.1f} g**. {guess:.0f} g of the total is still a guess: weigh the board and the motor first.")
    w(f"- The 3505 motor (45 g est) is the biggest single item and sits at the very tail, which is why the battery has to go forward. "
      f"A ~25 g 2205-class motor would still give far more thrust than this plane needs and would free ~20 g and move the CG forward. "
      f"Worth considering if the 3505 weighs in heavier than 45 g.")
    w("- Removed vs the dart: tube-launch parts, fins, nose servo cradle, tether collar; the prop guard is now bench-only. "
      "4S 450 → 3S 450 pack (a plane needs ~10 W, not ~60 W).")
    w("\n## 7. Motor choice: 3505 vs a ~27 g motor\n")
    w(f"| Motor | All-up mass | Margin to 250 g | Battery centre for {SM_TARGET*100:.0f}% static margin |")
    w("|---|---:|---:|---|")
    global MOTOR
    keep = MOTOR
    for mname in MOTORS:
        MOTOR = mname
        PARTS[:] = [p if p[0][6:] not in MOTORS else ("Motor " + mname, MOTORS[mname]) + p[2:] for p in PARTS]
        bx, _, _ = solve_layout(SM_TARGET)
        mt, _ = totals(resolve_parts(WING_X, bx))
        where = "pack reaching into the nose" if bx < NOSE_END + 31 else "in the battery bay"
        w(f"| {mname} | {mt:.0f} g | {MASS_LIMIT-mt:.0f} g | x = {bx:.0f} mm, {where} |")
    MOTOR = keep
    PARTS[:] = [p if p[0][6:] not in MOTORS else ("Motor " + keep, MOTORS[keep]) + p[2:] for p in PARTS]
    w("\nWith the 3505 the plane only just closes: zero mass margin and the battery at its forward limit, so any part that "
      "weighs in heavy breaks the 250 g limit or the CG. A ~27 g 2205/2206-class motor still gives 3-5x the thrust a 250 g "
      "plane needs and leaves real margin.\n")
    Path(__file__).with_name("BUDGET.md").write_text("\n".join(out) + "\n")
    print("\n".join(out))


if __name__ == "__main__":
    main()
