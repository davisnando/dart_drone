#!/usr/bin/env python3
"""Mass, CG, aero and power budget for the hand-launched camera plane.

Same 46 mm body as the dart. The wing is two all-moving halves, each turning on its own
carbon spar with its own servo; mid-wing, bolted to 20 mm discs flush in the body sides;
spacer rings set the wing x position. The tail plugs in: a V-tail, or only a
small fin (V-tail off). The swashplateless pusher gives thrust plus pitch/yaw under power.

Several setups are compared (CONFIGS). Edit the numbers, then run
`python3 sizing/budget.py` to regenerate sizing/BUDGET.md.

Source labels: spec = datasheet, est = estimated / textbook, guess = placeholder until measured.
"""
import math
from dataclasses import dataclass
from pathlib import Path

# ---------------------------------------------------------------- environment
RHO, G, NU = 1.225, 9.81, 1.46e-5
MASS_LIMIT = 250     # g, EASA open A1 sub-250 g (hard limit)

# ---------------------------------------------------------------- body (mm, x from nose tip)
BODY_OD = 46.0
R = BODY_OD / 2
NOSE_END, BATT_END, ELEC_END, EXT_END, TAIL_END = 50, 100, 150, 250, 320   # EXT_END = start of the tail section
PROP_X = 338
SADDLE_L = 80.0   # wing section length
SPACER_TOTAL = 20.0
SADDLE_RANGE = (ELEC_END + 40.0, ELEC_END + 60.0)  # wing pivot x: 0-40 mm of spacer rings in front of the wing section
PIVOT_STEPS = [SADDLE_RANGE[0] + 10.0 * i for i in range(3)]
BATT_RANGE = (45, BATT_END - 25)  # pack centre: from reaching into the nose to the bay rear
BATT_DEFAULT = (NOSE_END + BATT_END) / 2                # pack centred in its bay

# tail plug-ins (both sit on the same socket on top of the tail section)
VT_ROOT_LE, VT_ROOT_C, VT_TIP_C, VT_SPAN, VT_DIHEDRAL = 252.0, 48.0, 38.0, 137.0, 35.0
FIN_ROOT_LE, FIN_ROOT_C, FIN_TIP_C, FIN_H = 252.0, 48.0, 34.0, 90.0
TAIL_CLA, ETA_T = 3.0, 0.9

# drag, propulsion
CF_BODY, CF_WING = 0.009, 0.0085   # wing/tail: smooth 8-9% airfoil foam cores at Re 50-90k (was 0.012 for flat Depron)
CD_EXTRA_AREA = 0.0008    # camera face, antennas, stopped prop, root hubs (guess)
ETA_PROP_CRUISE, ETA_DRIVE, USABLE, MANEUVER = 0.55, 0.80, 0.75, 1.3
# Electronics (Nando 2026-12-16 23:02): off-the-shelf by default, his custom FOC board kept as an option.
#  "offshelf": Matek F405-miniTE (28x28, 5 g, 20x20 mount) on an adapter plate in the rails + 30 A AM32/BLHeli ESC.
#              A plain ESC can't do swashplateless cyclic, so pitch/yaw come from ruddervators on the V-tail (2 micro servos).
#  "moteus":   off-the-shelf cyclic (Nando 23:21, after jyjblrd/single-propeller-drone): Matek H743-MINI V3 (CAN) under the
#              adapter plate + mjbots moteus-c1 FOC controller in the tail, external AS5047P encoder behind the motor; fixed V-tail.
#  "custom":   Nando's 40x40 STM32F405 FC + FOC ESC in the rails; cyclic gives pitch/yaw under power, V-tail fixed.
ELECTRONICS = "offshelf"
PACK_MAH, PACK_G = 450, 38.0   # 3S 450 mAh (Nando 00:03: use 450; 300 mAh = 26 g)
PACK_WH = 11.1 * PACK_MAH / 1000


@dataclass
class Config:
    name: str
    sweep_le: float      # deg, leading-edge sweep
    span: float          # mm tip to tip incl. body
    root_c: float
    tip_c: float
    clmax: float         # est
    cla_2d: float        # 1/rad, est
    e: float             # Oswald, est
    tail: str            # "vtail" or "fin"
    sm: float            # target static margin, fraction of MAC
    airfoil: str


# Nando 2026-12-16 21:09: straight wing, smaller (sweep dropped). 600 mm is about the smallest that still
# hand-launches and glides well: below ~5.5 dm² stall passes ~8.5 m/s (see the size sweep in BUDGET.md §2).
CONFIGS = [
    Config("A: straight wing + V-tail", 0, 480, 100, 75, 1.1, 5.7, 0.78, "vtail", 0.08,
           "NACA 3409, hot-wire EPS core"),
    Config("B: straight wing, V-tail off (fin only)", 0, 480, 100, 75, 0.9, 5.5, 0.75, "fin", 0.05,
           "9% reflex (Cm0 +0.02), hot-wire EPS core"),
]
SIZE_SWEEP = [(560, 115, 85), (520, 110, 80), (480, 100, 75), (440, 95, 70), (400, 85, 65)]


# ---------------------------------------------------------------- geometry helpers
def wing_geom(c: Config):
    b = c.span / 1000
    S = b * (c.root_c + c.tip_c) / 2 / 1000
    lam = c.tip_c / c.root_c
    mac = 2 / 3 * c.root_c * (1 + lam + lam**2) / (1 + lam)
    y_mac = c.span / 6 * (1 + 2 * lam) / (1 + lam)          # mm from centreline
    AR = b**2 / S
    t_le = math.tan(math.radians(c.sweep_le))
    t_c4 = t_le - (1 - lam) / (AR * (1 + lam))               # quarter-chord sweep
    t_c2 = t_le - 2 * (1 - lam) / (AR * (1 + lam))
    k = c.cla_2d / (2 * math.pi)
    cla = 2 * math.pi * AR / (2 + math.sqrt(AR**2 * (1 + t_c2**2) / k**2 + 4))  # DATCOM / Helmbold
    return dict(S=S, mac=mac, y_mac=y_mac, AR=AR, lam=lam, t_le=t_le, t_c4=t_c4, cla=cla,
                k_ind=1 / (math.pi * c.e * AR))


def tail_geom(c: Config):
    if c.tail == "vtail":
        area = 2 * VT_SPAN * (VT_ROOT_C + VT_TIP_C) / 2 * 1e-6
        mac = 2 / 3 * VT_ROOT_C * (1 + VT_TIP_C / VT_ROOT_C + (VT_TIP_C / VT_ROOT_C) ** 2) / (1 + VT_TIP_C / VT_ROOT_C)
        sh = area * math.cos(math.radians(VT_DIHEDRAL)) ** 2
        sv = area * math.sin(math.radians(VT_DIHEDRAL)) ** 2
        x_ac = VT_ROOT_LE + 0.25 * mac + 5
        mass = cad_masses()["vtail_core"][0] + 0.8 + cad_masses()["vtail_mount"][0]   # NACA 0008 foam cores + tape + faired mount
        return dict(area=area, sh=sh, sv=sv, x_ac=x_ac, mass=mass)
    area = FIN_H * (FIN_ROOT_C + FIN_TIP_C) / 2 * 1e-6
    mac = 2 / 3 * FIN_ROOT_C * (1 + FIN_TIP_C / FIN_ROOT_C + (FIN_TIP_C / FIN_ROOT_C) ** 2) / (1 + FIN_TIP_C / FIN_ROOT_C)
    return dict(area=area, sh=0.0, sv=area, x_ac=FIN_ROOT_LE + 0.25 * mac + 8, mass=cad_masses()["fin_core"][0] + 0.4 + cad_masses()["fin_mount"][0])


# ---------------------------------------------------------------- parts
CAD_REPORT = Path(__file__).resolve().parent.parent / "cad" / "mass_report.md"


def cad_masses():
    out = {}
    for line in CAD_REPORT.read_text().splitlines():
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) == 6 and cells[0] and cells[0][0].islower():
            try:
                out[cells[0]] = (float(cells[4]), float(cells[5]))
            except ValueError:
                pass
    return out


def parts(c: Config, x_ac, batt_x):
    """(name, g, x, source, note). x_ac is the wing's aerodynamic centre (MAC quarter chord)."""
    w = wing_geom(c)
    t = tail_geom(c)
    x_saddle = saddle_x(c, x_ac)
    cad = cad_masses()

    def cadp(k):
        return cad[k]
    panel_area_dm2 = (w["S"] - BODY_OD / 1000 * c.root_c / 1000) * 100
    rows = [
        ("DJI O4 Air Unit camera module + lens mount", 4.1, 9, "spec", "8.2 g with camera, 9.2 g with lens mount; 5.1 g module"),
        ("DJI O4 Air Unit transmission module 30x30x6, above the FC", 5.1, (BATT_END + ELEC_END) / 2, "spec", ""),
        ("O4 antenna 80 mm, out of the top behind the wing", 0.75, EXT_END + 8, "spec", ""),
        ("Nose (CAD, LW-PLA)", *cadp("nose"), "est", ""),
        (f"Battery 3S {PACK_MAH} mAh LiPo + leads", PACK_G, batt_x, "est", "slides to trim CG"),
        ("Battery bay + hatch (CAD, LW-PLA)", cadp("battery_bay")[0] + cadp("hatch_cover")[0], (NOSE_END + BATT_END) / 2, "est", ""),
        *(([("FC Matek F405-miniTE (28x28, 5 g) on adapter plate (CAD)", 5.0 + 0.4 + cadp("fc_plate")[0], (BATT_END + ELEC_END) / 2, "spec", "plate slides in the FC rails"),
            ("ESC 30 A AM32/BLHeli_S single, with leads", 7.0, EXT_END + 42, "est", "on the tail floor, short motor leads"),
            ("Ruddervator servos x2 (EMAX ES9251 II, 4 g) + pushrods + tail tray (CAD)", 2 * 4.0 + 1.0 + cadp("tail_servo_tray")[0], EXT_END + 18, "spec", "in the tail section, pitch/yaw")])
          if ELECTRONICS == "offshelf" else
          [("FC Matek H743-MINI V3 (36x28, 7 g, CAN) on adapter plate (CAD)", 7.0 + 0.4 + cadp("fc_plate")[0], (BATT_END + ELEC_END) / 2, "spec", "plate slides in the FC rails"),
           ("moteus-c1 FOC controller (38x38x9, 8.9 g) + tray (CAD) + CAN lead", 8.9 + 1.0 + cadp("moteus_tray")[0], EXT_END + 30, "spec", "in the tail section, cyclic via CAN-FD"),
           ("AS5047P encoder breakout + shaft magnet, SPI to moteus", 1.5, TAIL_END - 12, "est", "on the sensor mount behind the motor")]
          if ELECTRONICS == "moteus" else
          [("FC + FOC ESC board 40x40", 12.0, (BATT_END + ELEC_END) / 2, "guess", "weigh Nando's board")]),
        ("RadioMaster RP1 V2 ELRS receiver + 65 mm T antenna", 2.2, (BATT_END + ELEC_END) / 2, "spec", "under the FC, antenna along the floor"),
        ("HGLRC M100 Mini GPS (M10), for return-to-launch", 2.6, (NOSE_END + BATT_END) / 2, "spec", "under the hatch cover, sky up"),
        ("Electronics bay (CAD, LW-PLA)", *cadp("electronics_bay"), "est", "rails for FC + O4 tray, RX cradle, antenna clips"),
        ("O4 tray (CAD)", cadp("vtx_tray")[0], (BATT_END + ELEC_END) / 2, "est", ""),
        ("Wing section (CAD, LW-PLA)", cadp("wing_section")[0], x_saddle, "est", "20 mm disc holes, moves with the wing"),
        ("Spacer rings 2 x 10 mm (CAD, LW-PLA)", cadp("spacer_10")[0],
         ((x_saddle - SADDLE_RANGE[0]) * (ELEC_END + (x_saddle - SADDLE_RANGE[0]) / 2) + (SADDLE_RANGE[1] - x_saddle) * (x_saddle + 40 + (SADDLE_RANGE[1] - x_saddle) / 2)) / SPACER_TOTAL, "est", "front/back split sets the wing x"),
        ("Tail + plug-in socket (CAD, LW-PLA)", *cadp("tail"), "est", ""),
        ("Motor plate, 1.5 mm CF", 2.0, TAIL_END - 1, "est", ""),
        ("Wiring, connectors, screws", 12.0, (BATT_END + EXT_END) / 2, "guess", ""),
        *([("Motor angle sensor board + mount (CAD)", 2.0 + cadp("sensor_mount")[0], TAIL_END - 12, "guess", "custom FOC only")]
          if ELECTRONICS == "custom" else []),
        ("Motor 2205 class (e.g. 2205 2300-2600 KV)", 28.0, TAIL_END + 5, "est", "Nando 22:46: back to the smaller motor"),
        ("Prop 5in, rigid hinged swashplateless hub", 6.0, PROP_X, "guess", ""),
        ("Pivot frame (CAD) + 4 brass bushings", cadp("pivot_frame")[0] + 1.2, x_saddle, "est", "glued in the wing section"),
        ("Pivot discs x2, 20 mm flush (CAD) + 4 M2 heat-set inserts", cadp("pivot_disc")[0] + 4 * 0.25, x_saddle, "est", ""),
        ("Wing root fairings/hubs x2 (CAD, PLA shell) + 4 M2 x 12 screws", cadp("wing_root_hub" if c.tail == "vtail" else "wing_root_hub_reflex")[0] + 4 * 0.35, x_saddle, "est", "blend the 20 mm disc into the airfoil"),
        ("Servo pushrods x2, 1 mm steel", 1.0, x_saddle, "est", ""),
        ("Wing servos x2 KST X06 V6 (6 g, 1.5 kg·cm at 6 V, steel gears), inline on their sides", 12.0, x_saddle, "spec", ""),
        ("Wing spars x2 + pivot half-shafts x2, CF tube 4x2 mm", (2 * (c.span / 2 - 10) / 1000 * 0.35 + 2 * 0.02) * 14.6, (x_saddle + x_ac) / 2, "est", "spar to 35% semi-span (the airfoil core carries the rest) + 20 mm half-shafts, 14.6 g/m"),
        (f"Wing cores x2 ({panel_area_dm2:.1f} dm²), {c.airfoil}", cadp("wing_core" if c.tail == "vtail" else "wing_core_reflex")[0] + 2.0, x_ac + 0.1 * w["mac"], "est",
         "EPS 20 kg/m³ (CAD volume) + 2 g LE tape/glue"),
        ("V-tail panels + plug-in mount" if c.tail == "vtail" else "Fin + plug-in mount", t["mass"], t["x_ac"], "est", ""),
    ]
    return rows


def saddle_x(c: Config, x_ac):
    """Saddle centre = where the spars leave the body (root quarter chord on the spar line)."""
    w = wing_geom(c)
    return x_ac - (w["y_mac"] - R) * w["t_c4"]


def totals(rows):
    m = sum(r[1] for r in rows)
    return m, sum(r[1] * r[2] for r in rows) / m


def neutral_point(c: Config, x_ac):
    w, t = wing_geom(c), tail_geom(c)
    tail = 0.0
    vh = 0.0
    if t["sh"] > 0:
        lt = t["x_ac"] - x_ac
        deda = 2 * w["cla"] / (math.pi * w["AR"])
        vh = t["sh"] * lt / (w["S"] * w["mac"])
        tail = ETA_T * (TAIL_CLA / w["cla"]) * (1 - deda) * vh
    cma_f = 0.012 * (BODY_OD / 1000) ** 2 * (PROP_X / 1000) / ((w["mac"] / 1000) * w["S"])  # per deg
    body = cma_f / (w["cla"] / 57.3)
    return x_ac + (tail - body) * w["mac"], vh


def solve(c: Config):
    """Wing x comes in 10 mm steps (spacer rings in front of / behind the wing section).
    For each step, trim the battery for the target static margin; pick the step that leaves the
    pack nearest the middle of its bay."""
    w = wing_geom(c)
    best = None
    for xp in PIVOT_STEPS:
        x_ac = xp   # straight wing: pivot at 25% root chord ~ aerodynamic centre
        b_best = None
        for j in range(0, 601):
            bx = BATT_RANGE[0] + j * (BATT_RANGE[1] - BATT_RANGE[0]) / 600
            m, cg = totals(parts(c, x_ac, bx))
            np_x, _ = neutral_point(c, x_ac)
            err = abs((np_x - cg) / w["mac"] - c.sm)
            if b_best is None or err < b_best[0]:
                b_best = (err, bx)
        score = b_best[0] * 100 + abs(b_best[1] - BATT_DEFAULT) / 100
        if best is None or score < best[0]:
            best = (score, x_ac, b_best[1])
    _, x_ac, bx = best
    rows = parts(c, x_ac, bx)
    m, cg = totals(rows)
    np_x, vh = neutral_point(c, x_ac)
    return dict(x_ac=x_ac, batt=bx, rows=rows, m=m, cg=cg, np=np_x, vh=vh, sm=(np_x - cg) / w["mac"],
                saddle=saddle_x(c, x_ac))


def cd0(c: Config):
    w, t = wing_geom(c), tail_geom(c)
    s_body = math.pi * BODY_OD / 1000 * PROP_X / 1000 * 0.9
    s_wing = 2 * (w["S"] - BODY_OD / 1000 * c.root_c / 1000) * 1.02
    return (1.2 * CF_BODY * s_body + CF_WING * (s_wing + 2 * t["area"] * 1.02) + CD_EXTRA_AREA) / w["S"]


def level(c, mass_g, v):
    w = wing_geom(c)
    W = mass_g / 1000 * G
    q = 0.5 * RHO * v**2
    cl = W / (q * w["S"])
    cd = cd0(c) + w["k_ind"] * cl**2
    return cl, cd, cl / cd, q * w["S"] * cd


def panknin_washout(c: Config, cl, sm):
    """Panknin's twist formula for a tailless swept wing (deg, + = washout), Cm0 of a flat plate = 0."""
    w = wing_geom(c)
    return cl * sm / (1.4e-5 * w["AR"] ** 1.43 * c.sweep_le)


# ---------------------------------------------------------------- report
def main():
    out = []
    w_ = out.append
    w_("# Mass, CG, aero and power budget: hand-launched camera plane\n")
    w_("Generated by `sizing/budget.py`. Edit the script, not this file. "
       "Source labels: **spec** = datasheet, **est** = estimate, **guess** = placeholder until weighed or tested.\n")
    w_("Layout: the dart's 46 mm body; two all-moving wing halves, each on its own carbon spar and servo; "
       f"**mid-wing: each half bolts with 2 M2 screws to a 20 mm disc flush in the body side**; wing x set by spacer rings in front of/behind the wing section (pivot x = {SADDLE_RANGE[0]:.0f} to {SADDLE_RANGE[1]:.0f} mm in 10 mm steps); "
       "a **plug-in tail**: V-tail, or a small fin only (V-tail off). Swashplateless 5\" pusher. "
       "No tube, no folding parts, no companion computer, under 250 g.\n")

    res = {c.name: solve(c) for c in CONFIGS}

    w_("## 1. Setups compared\n")
    w_("| | " + " | ".join(c.name for c in CONFIGS) + " |")
    w_("|---|" + "---:|" * len(CONFIGS))

    def row(label, f):
        w_(f"| {label} | " + " | ".join(f(c, wing_geom(c), res[c.name]) for c in CONFIGS) + " |")

    def vstall(c, g, r):
        return math.sqrt(2 * r['m'] / 1000 * G / (RHO * g['S'] * c.clmax))
    row("Span / root / tip chord", lambda c, g, r: f"{c.span:.0f} / {c.root_c:.0f} / {c.tip_c:.0f} mm")
    row("LE sweep / quarter-chord sweep", lambda c, g, r: f"{c.sweep_le:.0f}° / {math.degrees(math.atan(g['t_c4'])):.0f}°")
    row("Wing area, aspect ratio", lambda c, g, r: f"{g['S']*100:.2f} dm², {g['AR']:.1f}")
    row("Airfoil", lambda c, g, r: c.airfoil)
    row("All-up mass", lambda c, g, r: f"**{r['m']:.0f} g** ({MASS_LIMIT - r['m']:.0f} g margin)")
    row("Wing loading", lambda c, g, r: f"{r['m']/(g['S']*100):.1f} g/dm²")
    row("Stall speed", lambda c, g, r: f"**{vstall(c, g, r):.1f} m/s** (CL_max {c.clmax}, est)")
    row("Tail", lambda c, g, r: (f"V-tail 2 × {VT_SPAN:.0f} mm, {tail_geom(c)['area']*100:.1f} dm², V_h {r['vh']:.2f}"
                                  if c.tail == "vtail" else f"fin {FIN_H:.0f} mm tall, {tail_geom(c)['area']*100:.1f} dm²"))
    row("Static margin (target)", lambda c, g, r: f"{r['sm']*100:.0f}% MAC ({c.sm*100:.0f}%)")
    row("**Wing pivot x / spacers in front of the wing section**", lambda c, g, r: f"**x = {r['x_ac']:.0f} mm / {r['x_ac']-SADDLE_RANGE[0]:.0f} mm**")
    row("Wing aero centre / CG / neutral point", lambda c, g, r: f"{r['x_ac']:.0f} / {r['cg']:.0f} / {r['np']:.0f} mm")
    row("Battery centre", lambda c, g, r: f"x = {r['batt']:.0f} mm" + (" (reaching into the nose)" if r['batt'] < NOSE_END + 31 else ""))

    def pitch(c, g, r):
        q = 0.5 * RHO * 10**2
        m = g["cla"] * q * g["S"] * (r["cg"] - r["x_ac"]) / 1000 * math.radians(5)
        return f"{m*1000:+.0f} mN·m"
    row("Pitch from both halves +5° at 10 m/s (+ = nose up)", pitch)

    def glide(c, g, r):
        v = 1.35 * vstall(c, g, r)
        cl, cd, ld, D = level(c, r["m"], v)
        return f"L/D {ld:.1f} at {v:.1f} m/s, sink {v/ld:.2f} m/s"
    row("Motor-off glide (1.35 × stall)", glide)

    def ftime(c, g, r):
        v = 1.6 * vstall(c, g, r)
        cl, cd, ld, D = level(c, r["m"], v)
        p = D * v / (ETA_PROP_CRUISE * ETA_DRIVE) * MANEUVER
        return f"~{PACK_WH*USABLE/p*60:.0f} min ({p:.0f} W avg)"
    row(f"Flight time, 3S {PACK_MAH} (guess-heavy)", ftime)
    row("Pitch trim with the motor off", lambda c, g, r: ("V-tail ruddervators" if ELECTRONICS == "offshelf" else "V-tail trim tabs, cyclic under power") if c.tail == "vtail"
        else "reflex airfoil only (tailless plank)")
    w_("")

    w_("## 2. How small can the wing be?\n")
    w_("Same straight wing shape scaled down, V-tail on, CG at 8% margin, 2205-class motor:\n")
    w_("| Span | Area | Mass | Wing loading | Stall | Glide L/D | Touchdown energy |")
    w_("|---|---:|---:|---:|---:|---:|---:|")
    for span, rc, tc in SIZE_SWEEP:
        a = CONFIGS[0]
        cs = Config("s", 0, span, rc, tc, a.clmax, a.cla_2d, a.e, "vtail", 0.08, "")
        rs, gs = solve(cs), wing_geom(cs)
        vs = math.sqrt(2 * rs["m"] / 1000 * G / (RHO * gs["S"] * cs.clmax))
        _, _, ld, _ = level(cs, rs["m"], 1.35 * vs)
        mark = " ← chosen" if span == CONFIGS[0].span else ""
        w_(f"| {span} mm{mark} | {gs['S']*100:.1f} dm² | {rs['m']:.0f} g | {rs['m']/(gs['S']*100):.0f} g/dm² | {vs:.1f} m/s | {ld:.1f} | "
           f"{0.5*rs['m']/1000*(1.35*vs)**2:.0f} J |")
    w_("\nThe wing barely changes the mass (the body, motor and battery dominate), so a smaller wing mostly raises the stall "
       "speed and lowers the glide. Nando 2026-12-16 22:46: smaller motor and a much smaller plane. With the 2205 the plane is ~20 g lighter, so "
       "480 mm puts stall at ~8.5 m/s, right on the floor. Stall above ~8.5 m/s "
       "(440 mm and below) makes hand launches unreliable and the failsafe glide land harder; that is the floor for this design.\n")
    w_("## 3. What the numbers say\n")
    w_("- **Wing position.** Each setup needs the wing at a different place (spacer rings); mark them on the body and balance on the "
       "spar line before the first flight of each setup.")
    w_("- **Pitch.** Turning both halves together moves their lift at the wing's own aerodynamic centre, which stability "
       "keeps within a few mm of the CG. With the V-tail on the wing can sit a little ahead of the CG, so it adds some "
       "nose-up; with it off the effect is small and the wrong way. Main pitch under power: prop cyclic.")
    w_("- **V-tail off (B)** is a straight tailless plank: it needs reflexed panels, a forward CG (5% margin) and has no "
       "pitch control at all with the motor off, only trim. Fly A first.")
    w_("- Roll: the halves turned opposite ways, many times the motor torque. The body does not spin.\n")
    w_("## 4. Failsafe energy\n")
    w_("| Case | Touchdown | Energy |")
    w_("|---|---:|---:|")
    for c in CONFIGS:
        r = res[c.name]
        v = 1.35 * vstall(c, wing_geom(c), r)
        w_(f"| {c.name}: glide-down | {v:.0f} m/s | {0.5*r['m']/1000*v**2:.0f} J |")
    w_("| Old dart: motor cut at 120 m | ~43 m/s | ~200 J |\n")

    w_("## 5. Mass and CG per setup\n")
    for c in CONFIGS:
        r = res[c.name]
        w_(f"### {c.name}\n")
        w_("| Part | Mass (g) | x (mm) | Source | Note |")
        w_("|---|---:|---:|---|---|")
        for name, mm, x, src, note in r["rows"]:
            w_(f"| {name} | {mm:.1f} | {x:.0f} | {src} | {note} |")
        w_(f"| **Total** | **{r['m']:.1f}** | **CG {r['cg']:.0f}** | | |\n")
    w_("Still guesses in every table: board, wiring, sensor, prop (32 g). Weigh them and the motor first.\n")
    Path(__file__).with_name("BUDGET.md").write_text("\n".join(out) + "\n")
    print("\n".join(out))


if __name__ == "__main__":
    main()
