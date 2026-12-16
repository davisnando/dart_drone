"""Parametric airframe for the hand-launched camera plane (same 46 mm body as the dart, plus wings).

Run:  python cad/airframe.py      -> writes cad/stl/*.stl and cad/mass_report.md
Needs: pip install cadquery

Axis: x along the body, x=0 at the nose tip, prop at the rear. Print each section
standing on its rear face (no supports for the shells). Sections join with a slip
coupler and 2x M2 radial screws.

Labels on dimensions: [spec] datasheet, [est] estimate, [guess] measure and update.
"""
import math
from pathlib import Path
import cadquery as cq

OUT = Path(__file__).parent / "stl"

# ------------------------------------------------------------------ parameters
OD = 46.0            # body outer diameter (requirements: 46 mm in ~50 mm tube)
WALL = 1.0           # shell wall [guess: 2 perimeters of a 0.45 mm nozzle]
ID = OD - 2 * WALL
COUPLER_L = 10.0     # slip coupler length
COUPLER_GAP = 0.15   # radial clearance in the coupler
M2_CLEAR = 2.2
M2_TAP = 1.7

# section stations (x from nose tip, mm)
NOSE_END = 75.0      # nose: camera
BATT_END = 150.0     # battery bay: 3S 450 LiPo, slides (into the nose if needed) to trim CG
ELEC_END = 245.0     # electronics: 40x40 FC/ESC lengthwise, RX, GPS
EXT_END = 320.0      # tail extension: lengthens the tail arm
TAIL_END = 450.0     # tail: plug-in tail socket, motor mount face
# battery bay, electronics bay and extension share one 46 mm OD, so the wing saddle slides over
# x = 165..295 (saddle centre). Countersink the M2 coupler screws so the saddle passes them.

# wing saddle: split clamp ring that slides along the body; two spar bushings on a deck on top
# (shoulder wing). Each wing half turns on its own 4x2 mm carbon spar, driven by its own servo.
SADDLE_L = 36.0
SADDLE_T = 1.6       # ring wall
SPAR_D = 4.0
BUSH_OD, BUSH_L = 8.0, 30.0
DECK_H = 12.0        # deck height above the body top; spar axis at mid deck
DECK_L, DECK_W = 30.0, 27.0
SWEEP_C4 = {"straight": 2.0, "swept": 25.8}   # quarter-chord sweep, deg (from sizing/budget.py)
WINGS = {  # span, root chord, tip chord, LE sweep (deg) - match sizing/budget.py CONFIGS
    "straight": (760.0, 130.0, 95.0, 0.0),
    "swept": (800.0, 160.0, 90.0, 28.0),
}
PIVOT_FRAC = 0.25

# plug-in tail: a curved base that screws onto the top of the tail section, carrying either
# the V-tail (two slots at 35 deg) or a single vertical fin (V-tail off)
PLUG_X0, PLUG_L = 335.0, 112.0
VT_ROOT_C, VT_TIP_C, VT_SPAN, VT_DIHEDRAL = 115.0, 90.0, 260.0, 35.0
FIN_ROOT_C, FIN_TIP_C, FIN_H = 115.0, 75.0, 130.0
FOAM_SLOT = 3.4
PLUG_SCREW_X = (PLUG_X0 + 15, PLUG_X0 + PLUG_L - 25)

# camera: DJI O4 Air Unit camera module 13.44 x 12.36 x 16.50 mm [spec]
CAM_W, CAM_H, CAM_D = 13.6, 12.6, 16.5
NOSE_TIP_D = 20.0    # flat nose face that holds the camera window

# wing servos: 5 g class micro servo body [guess: check the chosen servo]
SERVO_L, SERVO_W, SERVO_H = 23.0, 11.5, 22.0   # length along x, width, height incl. spline

# battery: 3S 450 mAh LiPo pack ~ 58 x 30 x 15 mm [est], strapped to a floor
PACK_L, PACK_W, PACK_H = 62.0, 31.0, 17.0   # bay sized for a 4S 450 too

# board: 40x40 FC/ESC, 1.6 mm PCB, mounted lengthwise on the centre plane
PCB_W, PCB_T = 40.0, 1.6
RAIL_SLOT = PCB_T + 0.3

# motor: 3505 (35 mm stator, 5 mm stack) [Nando's choice]. Bell ~42 mm OD [est],
# mount M3 on 19x19 [guess; set from the chosen motor's drawing]
MOTOR_BELL_D = 42.0
MOTOR_PATTERN = 19.0
MOTOR_CENTER_HOLE = 10.0
M3_CLEAR = 3.2
MOUNT_T = 3.0

# prop guard for bench/tether (5" prop = 127 mm)
PROP_D = 127.0
GUARD_D = PROP_D + 12.0
GUARD_RING_W, GUARD_RING_T = 6.0, 1.6
PROP_X = 473.0

PLA = 1.24   # g/cm3
LWPLA = 0.75 # g/cm3, LW-PLA foamed at ~230 C [est]


def tube(x0, x1, od=OD, idd=ID):
    return (cq.Workplane("YZ").workplane(offset=x0)
            .circle(od / 2).circle(idd / 2).extrude(x1 - x0))


def coupler(x_joint):
    """Male coupler protruding rearward from a section that ends at x_joint."""
    od = ID - 2 * COUPLER_GAP
    c = tube(x_joint, x_joint + COUPLER_L, od, od - 2 * 1.2)
    # 2 tapped M2 holes, radial, along y
    for s in (1, -1):
        h = (cq.Workplane("XZ").workplane(offset=-s * OD).center(x_joint + COUPLER_L / 2, 0)
             .circle(M2_TAP / 2).extrude(2 * OD * s))
        c = c.cut(h)
    return c


def screw_holes(x):
    holes = cq.Workplane("XZ").workplane(offset=-OD).center(x, 0).circle(M2_CLEAR / 2).extrude(2 * OD)
    return holes


def nose():
    # ogive-ish nose: spline from flat camera face to full diameter
    L = 45.0
    prof = (cq.Workplane("XY")
            .moveTo(0, 0).lineTo(0, NOSE_TIP_D / 2)
            .spline([(L * 0.35, OD / 2 * 0.80), (L, OD / 2)], includeCurrent=True)
            .lineTo(NOSE_END, OD / 2).lineTo(NOSE_END, 0).close())
    solid = prof.revolve(360, (0, 0, 0), (1, 0, 0))
    inner = (cq.Workplane("XY")
             .moveTo(2.0, 0).lineTo(2.0, NOSE_TIP_D / 2 - WALL)
             .spline([(L * 0.35 + 2, OD / 2 * 0.80 - WALL), (L, ID / 2)], includeCurrent=True)
             .lineTo(NOSE_END + 1, ID / 2).lineTo(NOSE_END + 1, 0).close()
             .revolve(360, (0, 0, 0), (1, 0, 0)))
    body = solid.cut(inner)
    # camera pocket through the nose face
    cam = cq.Workplane("YZ").rect(CAM_W, CAM_H).extrude(WALL + CAM_D + 1)
    body = body.cut(cam)
    body = body.union(coupler(NOSE_END))
    return body


def battery_bay():
    b = tube(NOSE_END, BATT_END)
    # flat floor just below the axis that the pack sits on, with two strap slots
    floor_z = -PACK_H / 2 - 1.0
    chord = 2 * math.sqrt((ID / 2) ** 2 - floor_z ** 2)
    floor = cq.Workplane("XY").box(BATT_END - NOSE_END - 2 * COUPLER_L, chord + 1, 1.5).translate(
        ((NOSE_END + BATT_END) / 2, 0, floor_z - 0.75)).intersect(tube(NOSE_END, BATT_END, ID + 0.5, 0.01))
    for x in (NOSE_END + 25, BATT_END - 25):
        floor = floor.cut(cq.Workplane("XY").box(4, 22, 4).translate((x, 0, floor_z - 0.75)))
    b = b.union(floor)
    b = b.cut(screw_holes(NOSE_END + COUPLER_L / 2))
    # top hatch to load the pack
    hatch = cq.Workplane("XY").box(PACK_L - 10, 26, OD).translate(((NOSE_END + BATT_END) / 2, 0, OD / 2))
    b = b.cut(hatch)
    b = b.union(coupler(BATT_END))
    return b


def electronics_bay():
    b = tube(BATT_END, ELEC_END)
    # board rails on the centre plane (z=0) at y = +-20
    for s in (1, -1):
        rail = cq.Workplane("XY").box(ELEC_END - BATT_END - 2 * COUPLER_L, 3.0, 5.0).translate(
            ((BATT_END + ELEC_END) / 2, s * (ID / 2 - 1.0), 0))
        slot = cq.Workplane("XY").box(ELEC_END - BATT_END, 4.0, RAIL_SLOT).translate(
            ((BATT_END + ELEC_END) / 2, s * (PCB_W / 2 + 0.6), 0))
        b = b.union(rail.cut(slot))
    b = b.cut(screw_holes(BATT_END + COUPLER_L / 2))
    # cooling / access slots for the ESC
    for x in (BATT_END + 20, BATT_END + 32):
        b = b.cut(cq.Workplane("XY").box(12, 8, OD).translate((x, 0, -OD / 2)))
    b = b.union(coupler(ELEC_END))
    return b


def tail():
    # tail tapers to the motor: full OD to ~30 mm at the motor face
    L = TAIL_END - EXT_END
    prof = (cq.Workplane("XY").moveTo(EXT_END, 0).lineTo(EXT_END, OD / 2)
            .lineTo(TAIL_END - 12, OD / 2)
            .lineTo(TAIL_END, MOTOR_BELL_D / 2)
            .lineTo(TAIL_END, 0).close())
    outer = prof.revolve(360, (0, 0, 0), (1, 0, 0))
    inner = (cq.Workplane("XY").moveTo(EXT_END - 1, 0).lineTo(EXT_END - 1, ID / 2)
             .lineTo(TAIL_END - 12, ID / 2)
             .lineTo(TAIL_END - MOUNT_T, MOTOR_BELL_D / 2 - WALL - 1)
             .lineTo(TAIL_END - MOUNT_T, 0).close().revolve(360, (0, 0, 0), (1, 0, 0)))
    t = outer.cut(inner)
    # motor mount face: centre hole + 4x M2 on the pattern
    face = cq.Workplane("YZ").workplane(offset=TAIL_END - MOUNT_T - 0.5).circle(MOTOR_CENTER_HOLE / 2).extrude(MOUNT_T + 1)
    for dy in (-1, 1):
        for dz in (-1, 1):
            face = face.union(cq.Workplane("YZ").workplane(offset=TAIL_END - MOUNT_T - 0.5)
                              .center(dy * MOTOR_PATTERN / 2, dz * MOTOR_PATTERN / 2)
                              .circle(M3_CLEAR / 2).extrude(MOUNT_T + 1))
    t = t.cut(face)
    # motor wire + sensor cable pass
    t = t.cut(cq.Workplane("YZ").workplane(offset=TAIL_END - MOUNT_T - 0.5).center(0, 0).rect(4, 16).extrude(MOUNT_T + 1))
    t = t.cut(screw_holes(EXT_END + COUPLER_L / 2))
    # three bosses for the guard struts
    for i in range(3):
        a = math.radians(90 + i * 120)
        boss = (cq.Workplane("YZ").workplane(offset=EXT_END + 14)
                .center((OD / 2 - 2) * math.cos(a), (OD / 2 - 2) * math.sin(a)).circle(3.0).extrude(10))
        hole = (cq.Workplane("YZ").workplane(offset=EXT_END + 13)
                .center((OD / 2 - 2) * math.cos(a), (OD / 2 - 2) * math.sin(a)).circle(M2_TAP / 2).extrude(12))
        t = t.union(boss.intersect(tube(EXT_END, TAIL_END, OD, 0.01))).cut(hole)
    # plug-in tail socket: two internal bosses under the top wall, tapped M2
    for x in PLUG_SCREW_X:
        boss = cq.Workplane("XY").box(8, 8, 6).translate((x, 0, ID / 2 - 2)).intersect(tube(EXT_END, TAIL_END, ID + 0.5, 0.01))
        t = t.union(boss).cut(cq.Workplane("XY").circle(M2_TAP / 2).extrude(OD).translate((x, 0, 0)))
    return t


def guard():
    """Bench/tether prop guard: ring at the prop plane on 3 struts from the tail bosses."""
    ring = (cq.Workplane("YZ").workplane(offset=PROP_X - GUARD_RING_W / 2)
            .circle(GUARD_D / 2).circle(GUARD_D / 2 - GUARD_RING_T).extrude(GUARD_RING_W))
    g = ring
    for i in range(3):
        a = math.radians(90 + i * 120)
        r0 = OD / 2 - 2
        p0 = cq.Vector(EXT_END + 19, r0 * math.cos(a), r0 * math.sin(a))
        p1 = cq.Vector(PROP_X, (GUARD_D / 2 - 1) * math.cos(a), (GUARD_D / 2 - 1) * math.sin(a))
        d = p1 - p0
        strut = (cq.Workplane(cq.Plane(origin=p0, xDir=d.cross(cq.Vector(1, 0, 0)).normalized()
                                       if abs(d.normalized().x) < 0.99 else cq.Vector(0, 1, 0),
                                       normal=d.normalized()))
                 .rect(4.0, 2.4).extrude(d.Length))
        g = g.union(strut)
    return g


def wing_saddle(kind):
    """Sliding wing mount. Split ring clamps on the body with one M3 screw underneath;
    deck on top holds two servos (lying along x, outputs up) and two spar bushings swept back
    along the wing's quarter-chord line. Slide it to the x position given in sizing/BUDGET.md."""
    sweep = math.radians(SWEEP_C4[kind])
    ring = tube(0, SADDLE_L, OD + 2 * SADDLE_T, OD + 0.4)
    deck_w = 2 * (BUSH_L * math.cos(sweep) + 6)
    # lightening windows in the ring sides
    for sgn in (1, -1):
        ring = ring.cut(cq.Workplane("XY").box(SADDLE_L - 10, 12, 14).translate((SADDLE_L / 2, sgn * OD / 2, -4)))
    deck = cq.Workplane("XY").box(DECK_L, DECK_W, DECK_H + 4).translate((SADDLE_L / 2, 0, OD / 2 + DECK_H / 2))
    s = ring.union(deck)
    zc = OD / 2 + DECK_H / 2 + 2
    for sgn in (1, -1):
        d = cq.Vector(math.sin(sweep), sgn * math.cos(sweep), 0)
        p0 = cq.Vector(SADDLE_L / 2 - 3 * math.tan(sweep), sgn * 3, zc)
        bush = cq.Workplane(cq.Plane(origin=p0, xDir=cq.Vector(0, 0, 1), normal=d)).circle(BUSH_OD / 2).extrude(BUSH_L)
        hole = cq.Workplane(cq.Plane(origin=p0 - d * 2, xDir=cq.Vector(0, 0, 1), normal=d)).circle(SPAR_D / 2 + 0.15).extrude(BUSH_L + 4)
        s = s.union(bush).cut(hole)
    # two servo pockets in the deck, side by side, outputs up
    for sgn in (1, -1):
        s = s.cut(cq.Workplane("XY").box(SERVO_L, SERVO_W, DECK_H + 10).translate((SADDLE_L / 2, sgn * (SERVO_W / 2 + 0.6), OD / 2 + DECK_H / 2 + 3)))
    # wire hole into the body
    s = s.cut(cq.Workplane("XY").box(10, 6, 8).translate((SADDLE_L / 2, 0, OD / 2)))
    # split + clamp ears underneath
    s = s.cut(cq.Workplane("XY").box(SADDLE_L + 2, 1.5, 10).translate((SADDLE_L / 2, 0, -(OD / 2 + 2))))
    ears = cq.Workplane("XY").box(12, 10, 8).translate((SADDLE_L / 2, 0, -(OD / 2 + 6)))
    ears = ears.cut(cq.Workplane("XY").box(18, 1.5, 10).translate((SADDLE_L / 2, 0, -(OD / 2 + 6))))
    ears = ears.cut(cq.Workplane("XZ").center(SADDLE_L / 2, -(OD / 2 + 6)).circle(1.6).extrude(10, both=True))
    ears = ears.cut(tube(0, SADDLE_L, OD + 0.4, 0.01))
    return s.union(ears)


def _plug_base():
    base = tube(PLUG_X0, PLUG_X0 + PLUG_L, OD + 2.6, OD + 0.2).intersect(
        cq.Workplane("XY").box(PLUG_L, 28, OD).translate((PLUG_X0 + PLUG_L / 2, 0, OD / 2 + 8)))
    for x in PLUG_SCREW_X:
        base = base.cut(cq.Workplane("XY").circle(M2_CLEAR / 2).extrude(OD).translate((x, 0, 0)))
    return base


def _slot_rib(angle_deg):
    """Rib on the body top at angle_deg from horizontal (90 = vertical) with a foam slot."""
    rib = cq.Workplane("XY").box(PLUG_L - 20, 6.4, 9).translate((PLUG_X0 + PLUG_L / 2 + 5, 0, 4.5))
    slot = cq.Workplane("XY").box(PLUG_L + 2, FOAM_SLOT, 8).translate((PLUG_X0 + PLUG_L / 2, 0, 5.5))
    r = rib.cut(slot).rotate((0, 0, 0), (1, 0, 0), angle_deg - 90).translate((0, 0, OD / 2 + 0.5))
    return r


def vtail_mount():
    m = _plug_base()
    for sgn in (1, -1):
        rib = _slot_rib(90 - VT_DIHEDRAL)
        if sgn < 0:
            rib = rib.mirror("XZ")
        m = m.union(rib.translate((0, sgn * 6, 0)))
    return m


def fin_mount():
    return _plug_base().union(_slot_rib(90))


def wing_root_horn():
    """Clamp hub on a 4 mm spar with a pushrod arm; M2 pinch screw. One per panel."""
    hub = cq.Workplane("XZ").circle(4.5).circle(SPAR_D / 2 + 0.1).extrude(8)
    arm = cq.Workplane("XY").box(3, 8, 14).translate((0, -4, -9))
    h = hub.union(arm)
    h = h.cut(cq.Workplane("YZ").center(-4, -13).circle(0.8).extrude(5, both=True))   # pushrod Z-bend hole
    h = h.cut(cq.Workplane("XY").box(10, 8, 1.0).translate((0, -4, 4)))               # pinch slit
    return h


def tail_extension():
    b = tube(ELEC_END, EXT_END, OD, OD - 1.6)
    b = b.cut(screw_holes(ELEC_END + COUPLER_L / 2))
    b = b.union(coupler(EXT_END))
    return b


def wing_panel_outline(kind):
    """Flat cutting template of one wing panel (3 mm Depron), root at y=0. Spar line at 25% chord."""
    span, root, tip, le = WINGS[kind]
    semi = span / 2 - OD / 2
    dx = semi * math.tan(math.radians(le))
    pts = [(0, 0), (root, 0), (dx + tip, semi), (dx, semi)]
    return cq.Workplane("XY").polyline(pts).close()


def vtail_outline():
    pts = [(0, 0), (VT_ROOT_C, 0), (VT_ROOT_C, VT_SPAN), (VT_ROOT_C - VT_TIP_C, VT_SPAN)]
    return cq.Workplane("XY").polyline(pts).close()


def fin_outline():
    pts = [(0, 0), (FIN_ROOT_C, 0), (FIN_ROOT_C, FIN_H), (FIN_ROOT_C - FIN_TIP_C, FIN_H)]
    return cq.Workplane("XY").polyline(pts).close()


def hatch_cover():
    """Battery hatch cover: curved strip matching the body, held by the battery strap."""
    L = PACK_L - 10 + 6
    shell = tube(0, L, OD, ID).translate(((NOSE_END + BATT_END) / 2 - L / 2, 0, 0))
    window = cq.Workplane("XY").box(L, 26 + 6, OD).translate(((NOSE_END + BATT_END) / 2, 0, OD / 2))
    c = shell.intersect(window)
    # lip that sits inside the hatch opening
    lip = (tube(0, PACK_L - 10 - 0.6, ID, ID - 2.0).translate(((NOSE_END + BATT_END) / 2 - (PACK_L - 10 - 0.6) / 2, 0, 0))
           .intersect(cq.Workplane("XY").box(PACK_L - 10 - 0.6, 26 - 0.6, OD).translate(((NOSE_END + BATT_END) / 2, 0, OD / 2))))
    return c.union(lip)


PARTS = {
    "nose": (nose, LWPLA, 1),                     # LW-PLA: lighter, and soaks up landings
    "battery_bay": (battery_bay, LWPLA, 1),
    "hatch_cover": (hatch_cover, LWPLA, 1),
    "electronics_bay": (electronics_bay, LWPLA, 1),
    "tail_extension": (tail_extension, LWPLA, 1),
    "tail": (tail, LWPLA, 1),                     # glue a 1.5 mm CF motor plate on the face
    "wing_saddle": (lambda: wing_saddle("swept"), LWPLA, 1),   # brass bushings pressed in
    "wing_saddle_straight": (lambda: wing_saddle("straight"), LWPLA, 1),
    "wing_root_horn": (wing_root_horn, PLA, 2),   # CG reported in the part's own frame
    "vtail_mount": (vtail_mount, LWPLA, 1),
    "fin_mount": (fin_mount, LWPLA, 1),
    "guard": (guard, PLA, 1),                     # bench only, not flown
}
NOT_FLOWN_TOGETHER = {"guard", "wing_saddle_straight", "fin_mount"}


def main():
    OUT.mkdir(exist_ok=True)
    lines = ["# Printed parts: mass and CG check\n",
             "Generated by `cad/airframe.py`. Volumes from CAD; densities PLA 1.24, LW-PLA 0.75 g/cm³ [est]. "
             "Mass column includes the quantity. The guard is bench-only and not in the flying mass.\n",
             "| Part | Qty | Material | Volume (cm³) | Mass (g) | CG x (mm) |", "|---|---:|---|---:|---:|---:|"]
    total = 0
    for name, (fn, rho, qty) in PARTS.items():
        shape = fn()
        v = shape.val().Volume() / 1000
        cx = shape.val().Center().x
        m = v * rho * qty
        if name not in NOT_FLOWN_TOGETHER:
            total += m
        mat = "PLA" if rho == PLA else "LW-PLA"
        lines.append(f"| {name} | {qty} | {mat} | {v:.1f} | {m:.1f} | {cx:.0f} |")
        cq.exporters.export(shape, str(OUT / f"{name}.stl"), tolerance=0.05, angularTolerance=0.1)
    lines.append(f"| **Total printed (swept wing + V-tail)** | | | | **{total:.1f}** | |\n")
    tdir = OUT.parent / "templates"
    tdir.mkdir(exist_ok=True)
    for kind in WINGS:
        cq.exporters.export(wing_panel_outline(kind), str(tdir / f"wing_panel_{kind}_x2.dxf"))
    cq.exporters.export(vtail_outline(), str(tdir / "vtail_panel_x2.dxf"))
    cq.exporters.export(fin_outline(), str(tdir / "fin_x1.dxf"))
    lines.append("Foam cutting templates (1:1 DXF) in `cad/templates/`: wing panels (straight, swept), V-tail panel, fin. "
                 "Plug-in tail: `vtail_mount` or `fin_mount`, same two M2 screws. Saddles: `wing_saddle` (swept) or `wing_saddle_straight`.")
    Path(__file__).with_name("mass_report.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
