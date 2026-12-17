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
import airfoil as AF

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
NOSE_END = 50.0      # nose: camera
BATT_END = 100.0     # battery bay: 3S 450 LiPo, slides (into the nose if needed) to trim CG
ELEC_END = 150.0     # electronics: FC (30x30 class, 40x40 custom just fits), RX, GPS
SPACERS = (10.0, 10.0)   # spacer rings: put them in front of or behind the wing section
WING_SEC_L = 80.0
EXT_END = ELEC_END + sum(SPACERS) + WING_SEC_L   # = 250, tail section starts here (short 310 mm body, Nando 00:08)
WING_SEC_X0 = ELEC_END + 20.0  # nominal: 20 mm of spacers in front -> pivot at x = 240
CONE_L = 20.0       # tail cone to the motor bell, starts right behind the tail roots
TAIL_END = 320.0     # tail: plug-in tail socket, motor mount face
# Mid-wing (Nando 2026-12-16): the wing halves bolt to a 20 mm round disc in each body side, flush with
# the body (Nando's rocket-fin photo). Each disc is the end of a short pivot shaft in a frame inside the
# wing section; two servos sit one behind the other and drive the discs through horns and pushrods.
# Wing x is adjustable by moving spacer rings from in front of the wing section to behind it (10 mm steps).
SPAR_D = 4.0
DISC_D, DISC_T = 20.0, 4.0       # flush disc; 2 M2 heat-set inserts at x = +-6 mm
DISC_SCREW_DX = 6.0
BOSS_D = 10.0                    # boss behind the disc, turns in the frame bearing
WINGS = {  # span, root chord, tip chord, LE sweep (deg) - match sizing/budget.py CONFIGS
    "straight": (480.0, 100.0, 75.0, 0.0),
}
PIVOT_FRAC = 0.25
WING_TRAVEL = 12   # deg each way the wing half turns (servo travel, incl. trim)

# plug-in tail: a curved base that screws onto the top of the tail section, carrying either
# the V-tail (two slots at 35 deg) or a single vertical fin (V-tail off)
PLUG_X0, PLUG_L = 252.0, 48.0   # V-tail/fin root ends at the cone start, on the full-OD body (Nando 08:37)
VT_ROOT_C, VT_TIP_C, VT_SPAN, VT_DIHEDRAL = 48.0, 38.0, 137.0, 35.0
FIN_ROOT_C, FIN_TIP_C, FIN_H = 48.0, 34.0, 90.0
FOAM_SLOT = 3.4
PLUG_SCREW_X = (PLUG_X0 + 15, PLUG_X0 + PLUG_L - 25)
ANT_X = EXT_END + 8.0   # O4 antenna exit on top of the tail section

# camera: DJI O4 Air Unit camera module 13.44 x 12.36 x 16.50 mm [spec]
CAM_W, CAM_H, CAM_D = 13.6, 12.6, 16.5
NOSE_TIP_D = 20.0    # flat nose face that holds the camera window

# wing servos: 5 g class micro servo body [guess: check the chosen servo]. Mounted on their side,
# output shaft along y, so the arm swings in the same plane as the spar horn: straight pushrod along x.
SERVO_L, SERVO_W, SERVO_H = 20.0, 7.0, 20.0    # KST X06 V6 [spec]: 20 x 7 x 16.6 case (+ ~3.4 spline); along x, thickness, height

# battery: 3S 450 mAh LiPo pack ~ 58 x 30 x 15 mm [est], strapped to a floor
PACK_L, PACK_W, PACK_H = 50.0, 31.0, 17.0   # bay sized for a 4S 450 too

# Electronics (Nando 2026-12-16 23:02), keep in step with sizing/budget.py ELECTRONICS:
#  "offshelf": Matek F405-miniTE (28x28, 20x20 mount) hanging under an adapter plate in the FC rails, RX on top of
#              the plate, 30 A ESC + 2 ruddervator servos in the tail section, V-tail with hinged ruddervators.
#  "moteus":   Matek H743-MINI V3 (CAN) under the adapter plate, RX on top; mjbots moteus-c1 (38x38x9) flat on a tray in the
#              tail section; AS5047P encoder on the sensor mount behind the motor (SPI to the moteus); fixed V-tail, cyclic.
#  "custom":   Nando's 40x40 FC + FOC ESC directly in the rails, RX cradle on the floor, angle sensor, fixed V-tail.
ELECTRONICS = "offshelf"
MINI_FC = (36.0, 28.0, 1.6) if ELECTRONICS == "moteus" else (28.0, 28.0, 1.6)
MOTEUS = (38.0, 38.0, 9.0)
MOTEUS_X = EXT_END + 19.0
ESC_BOX = (24.0, 13.0, 5.0)
RUD_SERVO = (18.0, 7.9, 16.8)     # EMAX ES9251 II [spec], upright, shaft up
RUD_X = EXT_END + 16.0
RUD_HINGE = 0.30                  # ruddervator chord fraction
# board: 40x40 FC/ESC, 1.6 mm PCB, mounted lengthwise on the centre plane
PCB_W, PCB_T = 40.0, 1.6
TRAY_Z, TRAY_T = 4.8, 1.2   # O4 tray slot above the FC (module bottom at TRAY_Z + TRAY_T/2)
RAIL_SLOT = PCB_T + 0.3

# motor: 2205-class (Nando 2026-12-16 22:46: back to the smaller motor), ~28 g, bell ~28 mm OD [est],
# mount M3 on 19x19 [guess; set from the chosen motor's drawing]
MOTOR_BELL_D = 28.0
MOTOR_PATTERN = 16.0
MOTOR_CENTER_HOLE = 7.0
M3_CLEAR = 3.2
MOUNT_T = 3.0

# prop guard for bench/tether (5" prop = 127 mm)
PROP_D = 127.0
GUARD_D = PROP_D + 12.0
GUARD_RING_W, GUARD_RING_T = 6.0, 1.6
PROP_X = 338.0

PLA = 1.24   # g/cm3
LWPLA = 0.75 # g/cm3, LW-PLA foamed at ~230 C [est]
EPS = 0.020  # g/cm3, EPS foam ~20 kg/m3 for hot-wire cores [est]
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
    # board rails at y = +-20: lower slot holds the FC/ESC on the centre plane (z = 0), upper slot the
    # O4 tray (TRAY_Z). Both slide in from the front before the battery bay goes on.
    xm, Lr = (BATT_END + ELEC_END) / 2, ELEC_END - BATT_END - 2 * COUPLER_L
    for s in (1, -1):
        rail = cq.Workplane("XY").box(Lr, 3.5, 15.0).translate((xm, s * (ID / 2 - 1.2), 3.0))
        rail = rail.intersect(tube(BATT_END, ELEC_END, ID + 0.5, 0.01))
        for z, t in ((0.0, RAIL_SLOT), (TRAY_Z, TRAY_T + 0.3)):
            rail = rail.cut(cq.Workplane("XY").box(ELEC_END - BATT_END, 4.0, t).translate((xm, s * (PCB_W / 2 + 0.6), z)))
        b = b.union(rail)
    # receiver cradle under the FC: post from the floor with a 13.4 x 11.4 pocket, RX held by a dab of glue
    rx_x = xm + 8
    post = None if ELECTRONICS != "custom" else cq.Workplane("XY").box(16, 14, 16).translate((rx_x, 0, -ID / 2 + 8)).intersect(tube(BATT_END, ELEC_END, ID + 0.5, 0.01))
    if post is not None:
        post = post.cut(cq.Workplane("XY").box(13.4, 11.4, 3.5).translate((rx_x, 0, -ID / 2 + 16 - 1.5)))
        post = post.cut(cq.Workplane("XY").box(4, 20, 12).translate((rx_x, 0, -ID / 2 + 6)))     # lighten
        b = b.union(post)
    # ELRS antenna clips along the floor (2 hooks), zip-tie bar at the rear for the motor/servo bundle
    for x in (BATT_END + COUPLER_L + 4, ELEC_END - COUPLER_L - 4):
        hook = cq.Workplane("XY").box(3, 6, 4).translate((x, 9, -ID / 2 + 2.5)).intersect(tube(BATT_END, ELEC_END, ID + 0.5, 0.01))
        b = b.union(hook.cut(cq.Workplane("XY").box(4, 2, 1.8).translate((x, 9, -ID / 2 + 2.4))))
    bar = cq.Workplane("XY").box(3, 10, 3).translate((ELEC_END - COUPLER_L - 3, 0, ID / 2 - 2.5)).intersect(tube(BATT_END, ELEC_END, ID + 0.5, 0.01))
    b = b.union(bar.cut(cq.Workplane("XY").box(4, 4, 1.4).translate((ELEC_END - COUPLER_L - 3, 0, ID / 2 - 3))))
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
            .lineTo(TAIL_END - CONE_L, OD / 2)
            .lineTo(TAIL_END, MOTOR_BELL_D / 2)
            .lineTo(TAIL_END, 0).close())
    outer = prof.revolve(360, (0, 0, 0), (1, 0, 0))
    inner = (cq.Workplane("XY").moveTo(EXT_END - 1, 0).lineTo(EXT_END - 1, ID / 2)
             .lineTo(TAIL_END - CONE_L, ID / 2)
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
    # O4 antenna exit: 3.2 mm hole through a boss on top, ahead of the tail plug-in; antenna glued in a
    # short heat-shrink sleeve so it can flex on landing
    if ELECTRONICS == "offshelf":
        for y in (-7.5, 7.5):
            t = t.cut(cq.Workplane("XY").box(4, 2.5, 10).translate((RUD_X + 6, y, ID / 2)))   # ruddervator pushrods
    xa = ANT_X
    t = t.union(cq.Workplane("XY").circle(3.5).extrude(4).translate((xa, 0, ID / 2 - 3.5)).intersect(tube(EXT_END, TAIL_END, OD, 0.01)))
    t = t.cut(cq.Workplane("XY").circle(1.6).extrude(OD).translate((xa, 0, 0)))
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


def _section(kind, chord, y, t=None, frac=0.25, inner=0.0):
    """Closed polygon wire of an airfoil section in the plane at span station y (local frame:
    x chordwise, z up). The point at `frac` chord on the mean line sits at x = z = 0."""
    s = AF.SECTIONS[kind]
    t = s["t"] if t is None else t
    loop = AF.pts_inner(kind, chord, t, inner) if inner else AF.pts(kind, t)
    z0 = AF.camber_at(kind, frac)
    v = [cq.Vector((x - frac) * chord, y, (z - z0) * chord) for x, z in loop]
    if (v[0] - v[-1]).Length < 1e-3:
        v = v[:-1]
    return cq.Wire.makePolygon(v, close=True)


def _loft(sections):
    return cq.Workplane("XY").add(cq.Solid.makeLoft(sections, False))


def faired_root(kind, chord_root, chord_out, length, t_root, t_out=None, frac=0.25, wall=0.5):
    """Root fairing: a thin printed shell lofted from a fat section at the body (which covers the
    20 mm disc, or the tail mount) to the clean airfoil `length` mm out, closed by a 0.5 mm end wall (one perimeter) that
    the foam core glues to. Local frame: y = 0 at the body surface, +y outward."""
    t_out = AF.SECTIONS[kind]["t"] if t_out is None else t_out
    y_mid = length * 0.35
    t_mid = t_out + (t_root - t_out) * 0.35
    c_mid = chord_root + (chord_out - chord_root) * 0.35
    outer = _loft([_section(kind, chord_root, -6, t_root, frac), _section(kind, c_mid, y_mid, t_mid, frac),
                   _section(kind, chord_out, length, t_out, frac)])
    inner = _loft([_section(kind, chord_root, -6.5, t_root, frac, wall), _section(kind, c_mid, y_mid, t_mid, frac, wall),
                   _section(kind, chord_out, length - wall, t_out, frac, wall)])
    return outer, outer.cut(inner)


HUB_L = 14.0        # wing root fairing length (body surface to clean airfoil)
HUB_T_ROOT = 0.22   # fat root section: 26 mm thick at the pivot, covers the 20 mm disc


def wing_chord(y):
    """Local chord at distance y from the body centre line (straight taper from the body side)."""
    span, root, tip, le = WINGS["straight"]
    return root + (tip - root) * (y - OD / 2) / (span / 2 - OD / 2)


def wing_root_hub(kind="A"):
    """Wing root fairing + hub (Nando 2026-12-16: blend the connector into the wing). Printed shell, root
    face curved to the body, covering the 20 mm disc; inside, a 20 mm boss sits on the disc and takes the
    2 M2 x 12 screws (heads reached by a ball-end key through two small holes in the underside). The 4 mm
    carbon spar glues into the boss and runs out through the end wall into the foam core."""
    span, root, tip, le = WINGS["straight"]
    outer, h = faired_root(kind, root, wing_chord(OD / 2 + HUB_L), HUB_L, HUB_T_ROOT)
    boss = cq.Workplane("XZ").circle(DISC_D / 2).extrude(-10).translate((0, -6, 0)).intersect(outer)   # plate on the disc
    for dx in (-DISC_SCREW_DX, DISC_SCREW_DX):
        boss = boss.union(cq.Workplane("XZ").center(dx, 0).circle(2.6).extrude(-15).translate((0, -6, 0)))  # screw towers
    spar_tube = cq.Workplane("XZ").circle(SPAR_D / 2 + 1.2).extrude(-(HUB_L + 6)).translate((0, -6, 0)).intersect(outer)
    h = h.union(boss).union(spar_tube)
    # root face: clear of the body over the whole travel. The body is swept around the pivot axis through
    # +-WING_TRAVEL (+2 deg spare) and cut away, so the face follows the body at 0 deg and opens to a
    # small gap towards the top/bottom edges of the fat root (Nando 21:51: it must still rotate).
    body = cq.Workplane("YZ").circle(OD / 2 + 0.4).extrude(200).translate((-100, -OD / 2, 0))
    swept = body
    for a in range(-(WING_TRAVEL + 2), WING_TRAVEL + 3, 2):
        if a:
            swept = swept.union(body.rotate((0, 0, 0), (0, 1, 0), a))
    h = h.cut(swept)
    h = h.cut(cq.Workplane("XZ").circle(SPAR_D / 2 + 0.05).extrude(-(HUB_L + 10)).translate((0, 3, 0)))  # spar
    for dx in (-DISC_SCREW_DX, DISC_SCREW_DX):
        h = h.cut(cq.Workplane("XZ").center(dx, 0).circle(M2_CLEAR / 2).extrude(-12).translate((0, -1, 0)))
        h = h.cut(cq.Workplane("XZ").center(dx, 0).circle(2.1).extrude(-8).translate((0, 9, 0)))      # head clearance
        h = h.cut(cq.Workplane("XY").box(4.5, 6, 20).translate((dx, 12, -10)))                       # key access, underside
    return h


def wing_core(kind="A"):
    """Hot-wire-cut foam core of one wing half (EPS ~20 kg/m3), from the fairing's end wall to the tip,
    with the 4 mm spar hole at 25% chord. Root and tip templates in cad/templates/."""
    span, root, tip, le = WINGS["straight"]
    y0, y1 = OD / 2 + HUB_L, span / 2
    core = _loft([_section(kind, wing_chord(y0), 0), _section(kind, tip, y1 - y0)])
    return core.cut(cq.Workplane("XZ").circle(SPAR_D / 2).extrude(-(0.35 * span / 2 - y0)).translate((0, 0, 0)))


TAIL_FAIR_L = 10.0
TAIL_T_ROOT = 0.13


def tail_core(chord_root, chord_tip, length, hinge=None):
    """Foam core of a V-tail panel or the fin (NACA 0008), TE at x = 0 (straight TE), root at y = 0.
    hinge: chord fraction of a ruddervator, cut free with a 1 mm gap (tape hinge on top)."""
    core = _loft([_section("T", chord_root, 0, frac=1.0), _section("T", chord_tip, length, frac=1.0)])
    if hinge:
        a, b = -hinge * chord_root, -hinge * chord_tip
        gap = cq.Workplane("XY").polyline([(a - 0.5, -1), (a + 0.5, -1), (b + 0.5, length + 1), (b - 0.5, length + 1)]).close() \
            .extrude(20).translate((0, 0, -10))
        core = core.cut(gap)
    return core


def _tail_place(shape, dihedral, sgn):
    """Local surface frame (x chord with TE at 0, y span, z thickness) -> on top of the tail plug-in:
    span tilted `dihedral` deg up from horizontal (90 = fin), root on the plug base."""
    yb = 0.0 if dihedral >= 89 else 8.0
    zb = math.sqrt((OD / 2 + 1.3) ** 2 - yb ** 2)
    sh = shape.rotate((0, 0, 0), (1, 0, 0), dihedral).translate((PLUG_X0 + VT_ROOT_C, yb, zb))
    return sh if sgn > 0 else sh.mirror("XZ")


def _tail_fairing(chord_root, chord_tip, span):
    """Faired socket for one tail surface (NACA 0008 at the end wall, 13% at the root); the foam core
    glues to its end wall. Placed by the TE, which is straight like the panel."""
    c_out = chord_root + (chord_tip - chord_root) * TAIL_FAIR_L / span
    outer, f = faired_root("T", chord_root, c_out, TAIL_FAIR_L, TAIL_T_ROOT, frac=1.0)
    return f.union(outer.intersect(cq.Workplane("XY").box(400, 4, 60).translate((0, -4, 0))))   # solid foot (glue face on the base)


def _plug_base():
    base = tube(PLUG_X0, PLUG_X0 + PLUG_L, OD + 2.6, OD + 0.2).intersect(
        cq.Workplane("XY").box(PLUG_L, 28, OD).translate((PLUG_X0 + PLUG_L / 2, 0, OD / 2 + 8)))
    for x in PLUG_SCREW_X:
        base = base.cut(cq.Workplane("XY").circle(M2_CLEAR / 2).extrude(OD).translate((x, 0, 0)))
    return base


def vtail_mount():
    m = _plug_base()
    f = _tail_fairing(VT_ROOT_C, VT_TIP_C, VT_SPAN)
    for sgn in (1, -1):
        m = m.union(_tail_place(f, VT_DIHEDRAL, sgn))
    if ELECTRONICS == "offshelf":
        for y in (-7.5, 7.5):
            m = m.cut(cq.Workplane("XY").box(4, 2.5, 40).translate((RUD_X + 6, y, OD / 2)))
    return m.cut(cq.Workplane("YZ").circle(OD / 2 + 0.1).extrude(400))


def fin_mount():
    f = _tail_fairing(FIN_ROOT_C, FIN_TIP_C, FIN_H)
    return _plug_base().union(_tail_place(f, 90, 1)).cut(cq.Workplane("YZ").circle(OD / 2 + 0.1).extrude(400))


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


def section_template(kind, chord, frac=0.25, spar=True):
    """1:1 hot-wire template of an airfoil section (x chord from LE, y up), with the spar hole."""
    loop = AF.pts(kind)
    w = cq.Workplane("XY").polyline([(x * chord, z * chord) for x, z in loop[:-1]]).close()
    if spar:
        w = w.moveTo(frac * chord, AF.camber_at(kind, frac) * chord).circle(SPAR_D / 2)
    return w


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
    # GPS pocket on the underside of the cover (antenna faces the sky through 1 mm of LW-PLA)
    xg = (NOSE_END + BATT_END) / 2
    zt = math.sqrt((ID / 2) ** 2 - 9 ** 2) - 0.5
    rim = cq.Workplane("XY").box(18.4, 18.4, 3.5).translate((xg, 0, zt - 1.75))
    rim = rim.cut(cq.Workplane("XY").box(15.4, 15.4, 4).translate((xg, 0, zt - 2)))
    rim = rim.cut(cq.Workplane("XY").box(20, 4, 2).translate((xg, 0, zt - 3.2)))   # cable exit
    return c.union(lip).union(rim)


def vtx_tray():
    """O4 transmission module tray: slides into the upper rail slots above the FC. Module sits on it with
    double-sided foam tape; open centre for air, cable slot at the front."""
    L = 34.0
    xm = (BATT_END + ELEC_END) / 2
    t = cq.Workplane("XY").box(L, PCB_W + 0.6, TRAY_T).translate((xm, 0, TRAY_Z))
    t = t.cut(cq.Workplane("XY").box(L - 8, PCB_W - 12, TRAY_T + 1).translate((xm, 0, TRAY_Z)))
    t = t.union(cq.Workplane("XY").box(2, 32, 3).translate((xm - L / 2 + 1, 0, TRAY_Z + 1.5)))   # front stop
    return t


def fc_plate():
    """Off-the-shelf FC adapter: 1.6 mm plate that slides in the lower rail slots like Nando's 40x40 board.
    The 28x28 Matek F405-miniTE hangs under it on 4 M2 x 3 mm nylon standoffs (20x20); the RX sits on top,
    under the O4 tray. Cable notches front and rear."""
    xm = (BATT_END + ELEC_END) / 2
    L = ELEC_END - BATT_END - 2 * COUPLER_L
    p = cq.Workplane("XY").box(L, PCB_W - 0.2, PCB_T).translate((xm, 0, 0))
    p = p.cut(cq.Workplane("XY").box(L - 10, 18, 3).translate((xm, 0, 0)).cut(
        cq.Workplane("XY").box(14, 12, 3).translate((xm + 6, 0, 0))))           # lighten, keep an RX pad
    for dx in (-10, 10):
        for dy in (-10, 10):
            p = p.cut(cq.Workplane("XY").circle(1.1).extrude(4).translate((xm - 3 + dx, dy, -2)))
    return p


def tail_servo_tray():
    """Off-the-shelf only: glued in the tail section; two ruddervator servos upright side by side, pushrods up
    through two holes under the tail plug-in to horns on the ruddervators; ESC taped on top of the servos (short 310 mm body)."""
    x = RUD_X
    zf = -ID / 2 + 6
    t = cq.Workplane("XY").box(RUD_SERVO[0] + 4, 30, 1.6).translate((x, 0, zf))
    for y in (-7.5, 7.5):
        c = cq.Workplane("XY").box(RUD_SERVO[0] + 3, RUD_SERVO[1] + 2.4, 8).translate((x, y, zf + 4))
        c = c.cut(cq.Workplane("XY").box(RUD_SERVO[0] + 0.3, RUD_SERVO[1] + 0.3, 9).translate((x, y, zf + 4.8)))
        t = t.union(c)
    return t.intersect(tube(EXT_END, TAIL_END, ID - 0.3, 0.01))


def moteus_tray():
    """moteus option: a 40 mm wide plate glued in the tail section, the moteus-c1 on 4 M2 standoffs on its
    30.5 x 30.5 pattern [check against the c1 drawing], flat and level with the axis; phase leads straight back."""
    x = MOTEUS_X
    z = -MOTEUS[2] / 2 - 4.5
    t = cq.Workplane("XY").box(MOTEUS[0] + 2, 40, 1.6).translate((x, 0, z))
    t = t.cut(cq.Workplane("XY").box(MOTEUS[0] - 12, 24, 3).translate((x, 0, z)))
    for dx in (-15.25, 15.25):
        for dy in (-15.25, 15.25):
            t = t.union(cq.Workplane("XY").circle(2.2).circle(0.9).extrude(2.5).translate((x + dx, dy, z + 0.8)))
    return t.intersect(tube(EXT_END, TAIL_END, ID - 0.3, 0.01))


def sensor_mount():
    """Angle sensor board mount: ring glued inside the tail cone just ahead of the motor plate, two M2 standoffs
    on a 16 mm pattern [guess: set from Nando's sensor board]. Magnet on the motor shaft end faces the sensor."""
    x0 = TAIL_END - MOUNT_T - 12
    r_in = MOTOR_BELL_D / 2 - WALL - 1.5
    ring = cq.Workplane("YZ").workplane(offset=x0).circle(r_in).circle(r_in - 2.5).extrude(2.0)
    for dy in (-8, 8):   # standoffs left/right, so the motor and sensor cables pass over the top
        so = cq.Workplane("YZ").workplane(offset=x0).center(dy, 0).circle(2.4).circle(M2_TAP / 2).extrude(6)
        arm = cq.Workplane("XY").box(2, abs(r_in - 8) + 1, 4).translate((x0 + 1, math.copysign((r_in + 8) / 2, dy), 0))
        ring = ring.union(so).union(arm)
    ring = ring.cut(cq.Workplane("XY").box(10, 10, 8).translate((x0, 0, r_in - 2)))   # cable notch at the top
    return ring


PARTS = {
    "nose": (nose, LWPLA, 1),                     # LW-PLA: lighter, and soaks up landings
    "battery_bay": (battery_bay, LWPLA, 1),
    "hatch_cover": (hatch_cover, LWPLA, 1),
    "electronics_bay": (electronics_bay, LWPLA, 1),
    "wing_section": (wing_section, LWPLA, 1),
    "spacer_10": (lambda: spacer(10.0), LWPLA, 2),
    "tail": (tail, LWPLA, 1),                     # glue a 1.5 mm CF motor plate on the face
    "pivot_frame": (pivot_frame, PLA_SMALL, 1),
    "vtx_tray": (vtx_tray, PLA_SMALL, 1),
    "fc_plate": (fc_plate, PLA_SMALL, 1),               # off-the-shelf FC only
    "tail_servo_tray": (tail_servo_tray, PLA_SMALL, 1), # off-the-shelf only
    "moteus_tray": (moteus_tray, PLA_SMALL, 1),         # moteus option only
    "sensor_mount": (sensor_mount, PLA_SMALL, 1),
    "wing_root_hub": (wing_root_hub, PLA, 2),           # thin shell + screw towers; CG in the part's own frame
    "wing_root_hub_reflex": (lambda: wing_root_hub("B"), PLA, 2),   # V-tail off (B) wing
    "wing_core": (wing_core, EPS, 2),                   # hot-wire foam, part's own frame
    "wing_core_reflex": (lambda: wing_core("B"), EPS, 2),
    "vtail_core": (lambda: tail_core(VT_ROOT_C + (VT_TIP_C - VT_ROOT_C) * TAIL_FAIR_L / VT_SPAN, VT_TIP_C, VT_SPAN - TAIL_FAIR_L), EPS, 2),
    "fin_core": (lambda: tail_core(FIN_ROOT_C + (FIN_TIP_C - FIN_ROOT_C) * TAIL_FAIR_L / FIN_H, FIN_TIP_C, FIN_H - TAIL_FAIR_L), EPS, 1),
    "pivot_disc": (pivot_disc, PLA_SMALL, 2),         # flush 20 mm discs, 2 M2 inserts each
    "vtail_mount": (vtail_mount, LWPLA, 1),
    "fin_mount": (fin_mount, LWPLA, 1),
    "guard": (guard, PLA, 1),                     # bench only, not flown
}
NOT_FLOWN_TOGETHER = {"guard", "fin_mount", "wing_root_hub_reflex"} | (
    {"offshelf": {"sensor_mount", "moteus_tray"}, "moteus": {"tail_servo_tray"},
     "custom": {"fc_plate", "tail_servo_tray", "moteus_tray"}}[ELECTRONICS])
NOT_PRINTED = {"wing_core", "wing_core_reflex", "vtail_core", "fin_core"}


def main():
    OUT.mkdir(exist_ok=True)
    lines = ["# Printed parts: mass and CG check\n",
             "Generated by `cad/airframe.py`. Volumes from CAD; densities PLA 1.24, LW-PLA 0.75 g/cm³ [est]. "
             "Mass column includes the quantity. The guard is bench-only and not in the flying mass; foam cores are listed but not in the printed total.\n",
             "| Part | Qty | Material | Volume (cm³) | Mass (g) | CG x (mm) |", "|---|---:|---|---:|---:|---:|"]
    total = 0
    for name, (fn, rho, qty) in PARTS.items():
        shape = fn()
        v = shape.val().Volume() / 1000
        cx = shape.val().Center().x
        m = v * rho * qty
        if name not in NOT_FLOWN_TOGETHER | NOT_PRINTED:
            total += m
        mat = {PLA: "PLA", LWPLA: "LW-PLA", EPS: "EPS foam 20 kg/m³"}.get(rho, "PLA 25% infill")
        lines.append(f"| {name} | {qty} | {mat} | {v:.1f} | {m:.1f} | {cx:.0f} |")
        cq.exporters.export(shape, str(OUT / f"{name}.stl"), tolerance=0.05, angularTolerance=0.1)
    lines.append(f"| **Total printed (with V-tail)** | | | | **{total:.1f}** | |\n")
    tdir = OUT.parent / "templates"
    tdir.mkdir(exist_ok=True)
    for kind in WINGS:
        cq.exporters.export(wing_panel_outline(kind), str(tdir / "wing_panel_x2.dxf"))
    for kind, tag in (("A", "naca3409"), ("B", "reflex9")):
        cq.exporters.export(section_template(kind, wing_chord(OD / 2 + HUB_L)), str(tdir / f"wing_root_{tag}.dxf"))
        cq.exporters.export(section_template(kind, WINGS["straight"][2]), str(tdir / f"wing_tip_{tag}.dxf"))
    vt_r = VT_ROOT_C + (VT_TIP_C - VT_ROOT_C) * TAIL_FAIR_L / VT_SPAN
    cq.exporters.export(section_template("T", vt_r, spar=False), str(tdir / "vtail_root_naca0008.dxf"))
    cq.exporters.export(section_template("T", VT_TIP_C, spar=False), str(tdir / "vtail_tip_naca0008.dxf"))
    fin_r = FIN_ROOT_C + (FIN_TIP_C - FIN_ROOT_C) * TAIL_FAIR_L / FIN_H
    cq.exporters.export(section_template("T", fin_r, spar=False), str(tdir / "fin_root_naca0008.dxf"))
    cq.exporters.export(section_template("T", FIN_TIP_C, spar=False), str(tdir / "fin_tip_naca0008.dxf"))
    cq.exporters.export(vtail_outline(), str(tdir / "vtail_panel_x2.dxf"))
    cq.exporters.export(fin_outline(), str(tdir / "fin_x1.dxf"))
    lines.append("Templates (1:1 DXF) in `cad/templates/`: planforms (wing, V-tail, fin) and hot-wire root/tip sections (wing NACA 3409 or 9% reflex, tail NACA 0008). Foam cores: hot-wire cut EPS ~20 kg/m³, LE taped. "
                 "Plug-in tail: `vtail_mount` or `fin_mount`, same two M2 screws. Wing: `wing_section` + `pivot_frame` (glued in) + `pivot_disc` x2 (flush 20 mm, 2 M2 inserts) + `wing_root_hub` x2 (2 M2 screws each); `spacer_10` x2 move the wing in 10 mm steps (pivot x 190/200/210).")
    Path(__file__).with_name("mass_report.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
