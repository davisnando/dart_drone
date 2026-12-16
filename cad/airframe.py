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
ELEC_END = 205.0     # electronics: 40x40 FC/ESC lengthwise, RX, GPS
SPACERS = (10.0, 10.0, 20.0)   # spacer rings: put them in front of or behind the wing section
WING_SEC_L = 80.0
EXT_END = ELEC_END + sum(SPACERS) + WING_SEC_L   # = 325, tail section starts here
WING_SEC_X0 = ELEC_END + 20.0  # nominal: 20 mm of spacers in front -> pivot at x = 265
TAIL_END = 450.0     # tail: plug-in tail socket, motor mount face
# Mid-wing (Nando 2026-12-16): the wing halves bolt to a 20 mm round disc in each body side, flush with
# the body (Nando's rocket-fin photo). Each disc is the end of a short pivot shaft in a frame inside the
# wing section; two servos sit one behind the other and drive the discs through horns and pushrods.
# Wing x is adjustable by moving spacer rings from in front of the wing section to behind it (10 mm steps).
SPAR_D = 4.0
DISC_D, DISC_T = 20.0, 4.0       # flush disc; 2 M2 heat-set inserts at x = +-6 mm
DISC_SCREW_DX = 6.0
BOSS_D = 10.0                    # boss behind the disc, turns in the frame bearing
WINGS = {  # span, root chord, tip chord, LE sweep (deg) - match sizing/budget.py CONFIGS
    "straight": (600.0, 120.0, 90.0, 0.0),
}
PIVOT_FRAC = 0.25

# plug-in tail: a curved base that screws onto the top of the tail section, carrying either
# the V-tail (two slots at 35 deg) or a single vertical fin (V-tail off)
PLUG_X0, PLUG_L = 345.0, 100.0
VT_ROOT_C, VT_TIP_C, VT_SPAN, VT_DIHEDRAL = 100.0, 70.0, 150.0, 35.0
FIN_ROOT_C, FIN_TIP_C, FIN_H = 100.0, 60.0, 100.0
FOAM_SLOT = 3.4
PLUG_SCREW_X = (PLUG_X0 + 15, PLUG_X0 + PLUG_L - 25)

# camera: DJI O4 Air Unit camera module 13.44 x 12.36 x 16.50 mm [spec]
CAM_W, CAM_H, CAM_D = 13.6, 12.6, 16.5
NOSE_TIP_D = 20.0    # flat nose face that holds the camera window

# wing servos: 5 g class micro servo body [guess: check the chosen servo]. Mounted on their side,
# output shaft along y, so the arm swings in the same plane as the spar horn: straight pushrod along x.
SERVO_L, SERVO_W, SERVO_H = 23.0, 11.5, 22.0   # length along x, thickness, height incl. spline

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
PLA_SMALL = 1.24 * 0.65  # small PLA parts at 3 perimeters + 25% infill: ~65% of solid [est]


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


def wing_section():
    """80 mm body section, pivot at its middle (local x=0..80, built at the nominal spot).
    A 20.6 mm hole in each side with a bearing collar inside; the pivot frame glues in."""
    x0, x1 = WING_SEC_X0, WING_SEC_X0 + WING_SEC_L
    xc = (x0 + x1) / 2
    b = tube(x0, x1)
    for sgn in (1, -1):
        collar = (cq.Workplane("XZ").center(xc, 0).circle(DISC_D / 2 + 3).extrude(-5)
                  .translate((0, -sgn * 0, 0)))
        collar = collar.translate((0, (ID / 2 - 5) if sgn > 0 else -(ID / 2), 0))
        b = b.union(collar.intersect(tube(x0, x1, ID + 1, 0.01)))
        b = b.cut(cq.Workplane("XZ").center(xc, 0).circle(DISC_D / 2 + 0.3).extrude(-12).translate((0, (OD / 2 - 10) if sgn > 0 else -(OD / 2 + 2), 0)))
    b = b.cut(screw_holes(x0 + COUPLER_L / 2))
    b = b.union(coupler(x1))
    return b


def spacer(L):
    s = tube(0, L).union(coupler(L))
    return s.cut(screw_holes(COUPLER_L / 2 if L > COUPLER_L else L / 2)).translate((ELEC_END, 0, 0))


def pivot_frame():
    """Glued inside the wing section (x centred on the pivot): a centre block where both half-shafts
    end, two boss bearings behind the discs, and two servo cradles front and rear (servos on their
    sides, shafts along y, arms swing in the x-z plane like the horns)."""
    xc = WING_SEC_X0 + WING_SEC_L / 2
    floor_z = -ID / 2 + 3
    base = cq.Workplane("XY").box(WING_SEC_L - 2 * COUPLER_L - 4, 30, 2.4).translate((xc, 0, floor_z + 1.2))
    f = base
    centre = cq.Workplane("XY").box(12, 8, -floor_z + 6).translate((xc, 0, (floor_z + 6) / 2))
    centre = centre.cut(cq.Workplane("XZ").center(xc, 0).circle(SPAR_D / 2 + 0.15).extrude(10, both=True))
    f = f.union(centre)
    for sgn in (1, -1):
        y = sgn * (ID / 2 - 5 - DISC_T - 4)
        brg = cq.Workplane("XY").box(16, 4, -floor_z + 8).translate((xc, y, (floor_z + 8) / 2))
        brg = brg.cut(cq.Workplane("XZ").center(xc, 0).circle(BOSS_D / 2 + 0.2).extrude(10, both=True).translate((0, y, 0)))
        f = f.union(brg)
    for xs in (xc - 25, xc + 25):
        cradle = cq.Workplane("XY").box(SERVO_L + 3, SERVO_H, SERVO_W + 2).translate((xs, 0, floor_z + 2.4 + (SERVO_W + 2) / 2))
        cradle = cradle.cut(cq.Workplane("XY").box(SERVO_L, SERVO_H + 2, SERVO_W + 2).translate((xs, 0, floor_z + 3.6 + (SERVO_W + 2) / 2)))
        f = f.union(cradle)
    return f.intersect(tube(WING_SEC_X0, WING_SEC_X0 + WING_SEC_L, ID - 0.4, 0.01))


def pivot_disc():
    """Disc flush with the body side (outer face follows the body curve), boss behind it, 4 mm
    half-shaft hole. Two M2 heat-set inserts take the wing's screws. Local: y = 0 at the body
    surface, inward = -y. A horn on the boss is driven by the servo pushrod."""
    # XZ workplane: extrude(+L) goes toward -y
    d = cq.Workplane("XZ").circle(DISC_D / 2).extrude(DISC_T + 2).translate((0, 2, 0))       # y from +2 to -DISC_T
    d = d.intersect(cq.Workplane("YZ").circle(OD / 2).extrude(40).translate((-20, -OD / 2, 0)))  # outer face = body curve
    boss = cq.Workplane("XZ").circle(BOSS_D / 2).extrude(10).translate((0, -DISC_T + 0.5, 0))
    horn = cq.Workplane("XY").box(3, 4, 12).translate((0, -DISC_T - 6, -BOSS_D / 2 - 4))
    d = d.union(boss).union(horn)
    d = d.cut(cq.Workplane("YZ").center(-DISC_T - 6, -BOSS_D / 2 - 8).circle(0.6).extrude(5, both=True))   # pushrod hole
    d = d.cut(cq.Workplane("XZ").circle(SPAR_D / 2 + 0.05).extrude(DISC_T + 12).translate((0, -2, 0)))   # half-shaft
    for dx in (-DISC_SCREW_DX, DISC_SCREW_DX):
        d = d.cut(cq.Workplane("XZ").center(dx, 0).circle(1.6).extrude(5).translate((0, 1, 0)))   # M2 insert
    return d


def wing_root_hub():
    """Wing root: a 20 mm boss whose face sits on the disc (curved like the body, Nando's photo),
    held by 2 M2 x 12 screws put in from the boss's outer end. The rib grips the 3 mm foam; the
    wing's 4 mm carbon spar glues into the boss centre."""
    span, root, tip, le = WINGS["straight"]
    boss_l = 9.0
    boss = cq.Workplane("XZ").circle(DISC_D / 2).extrude(-boss_l)
    rib = cq.Workplane("XY").box(root * 0.45, 10, 6).translate((root * 0.45 / 2 - PIVOT_FRAC * root, boss_l + 3, 0))
    rib = rib.cut(cq.Workplane("XY").box(root, 10, 3.2).translate((root * 0.45 / 2 - PIVOT_FRAC * root, boss_l + 5, 0)))
    h = boss.union(rib)
    h = h.cut(cq.Workplane("YZ").circle(OD / 2 + 0.2).extrude(80).translate((-40, -OD / 2, 0)))     # curved face
    h = h.cut(cq.Workplane("XZ").circle(SPAR_D / 2 + 0.05).extrude(-(boss_l + 20)).translate((0, 3, 0)))  # spar
    for dx in (-DISC_SCREW_DX, DISC_SCREW_DX):
        h = h.cut(cq.Workplane("XZ").center(dx, 0).circle(M2_CLEAR / 2).extrude(-(boss_l + 2)).translate((0, 1, 0)))
        h = h.cut(cq.Workplane("XZ").center(dx, 0).circle(2.0).extrude(-6).translate((0, boss_l - 5, 0)))  # screw head
    return h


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
    "wing_section": (wing_section, LWPLA, 1),
    "spacer_10": (lambda: spacer(10.0), LWPLA, 2),
    "spacer_20": (lambda: spacer(20.0), LWPLA, 1),
    "tail": (tail, LWPLA, 1),                     # glue a 1.5 mm CF motor plate on the face
    "pivot_frame": (pivot_frame, PLA_SMALL, 1),
    "wing_root_hub": (wing_root_hub, PLA_SMALL, 2),     # CG in the part's own frame
    "pivot_disc": (pivot_disc, PLA_SMALL, 2),         # flush 20 mm discs, 2 M2 inserts each
    "vtail_mount": (vtail_mount, LWPLA, 1),
    "fin_mount": (fin_mount, LWPLA, 1),
    "guard": (guard, PLA, 1),                     # bench only, not flown
}
NOT_FLOWN_TOGETHER = {"guard", "fin_mount"}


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
        mat = {PLA: "PLA", LWPLA: "LW-PLA"}.get(rho, "PLA 25% infill")
        lines.append(f"| {name} | {qty} | {mat} | {v:.1f} | {m:.1f} | {cx:.0f} |")
        cq.exporters.export(shape, str(OUT / f"{name}.stl"), tolerance=0.05, angularTolerance=0.1)
    lines.append(f"| **Total printed (with V-tail)** | | | | **{total:.1f}** | |\n")
    tdir = OUT.parent / "templates"
    tdir.mkdir(exist_ok=True)
    for kind in WINGS:
        cq.exporters.export(wing_panel_outline(kind), str(tdir / "wing_panel_x2.dxf"))
    cq.exporters.export(vtail_outline(), str(tdir / "vtail_panel_x2.dxf"))
    cq.exporters.export(fin_outline(), str(tdir / "fin_x1.dxf"))
    lines.append("Foam cutting templates (1:1 DXF) in `cad/templates/`: wing panel, V-tail panel, fin. "
                 "Plug-in tail: `vtail_mount` or `fin_mount`, same two M2 screws. Wing: `wing_section` + `pivot_frame` (glued in) + `pivot_disc` x2 (flush 20 mm, 2 M2 inserts) + `wing_root_hub` x2 (2 M2 screws each); `spacer_10` x2 + `spacer_20` move the wing in 10 mm steps.")
    Path(__file__).with_name("mass_report.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
