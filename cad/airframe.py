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
ELEC_END = 215.0     # electronics: 40x40 FC/ESC lengthwise, RX, GPS
WING_END = 260.0     # wing section: two pivot spars + two wing servos + elevator servo
EXT_END = 320.0      # tail extension: lengthens the tail arm
TAIL_END = 450.0     # tail: V-tail root sockets, elevator servo, motor mount face

# wing pivots: two 4x2 mm carbon spars cross the body side by side (each panel on its own spar)
WING_X = (ELEC_END + WING_END) / 2
SPAR_D = 4.0
SPAR_DX = 7.0        # spars at WING_X -/+ 7 mm (left panel front, right panel rear)
SPAR_Z = 8.0         # above the centre line, battery leads pass below
BUSH_OD = 8.0
SPAN, ROOT_C, TIP_C, PIVOT_FRAC = 760.0, 130.0, 95.0, 0.25

# V-tail: two fixed 3 mm Depron panels in slots, 35 deg up, elevators on one servo
VT_ROOT_LE, VT_ROOT_C, VT_TIP_C, VT_SPAN, VT_DIHEDRAL = 335.0, 115.0, 90.0, 195.0, 35.0
VT_SLOT_W = 3.4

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
    for x in (BATT_END + 22, BATT_END + 42):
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
    # V-tail root slots, 35 deg above horizontal on each side
    for sgn in (1, -1):
        ang = math.radians(VT_DIHEDRAL) * sgn
        slot = (cq.Workplane("XY").box(VT_ROOT_C, VT_SLOT_W, OD)
                .translate((VT_ROOT_LE + VT_ROOT_C / 2, 0, OD / 2 + ID / 2 - 6))
                .rotate((0, 0, 0), (1, 0, 0), -math.degrees(math.pi / 2 - ang) * sgn))
        t = t.cut(slot.intersect(tube(EXT_END, TAIL_END - 2, OD + 2, ID - 10)))
    # elevator pushrod exits (servo sits in the wing section; 0.8 mm carbon rods in PTFE tubes)
    for sgn in (1, -1):
        t = t.cut(cq.Workplane("XY").box(10, 3, 6).translate((VT_ROOT_LE + VT_ROOT_C * 0.7, sgn * (ID / 2 - 2), 8)))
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
    """Wing station: two spar bushings across the body and a tray for the two wing servos."""
    b = tube(ELEC_END, WING_END)
    for dx in (-SPAR_DX, SPAR_DX):
        bush = (cq.Workplane("XZ").workplane(offset=-ID / 2).center(WING_X + dx, SPAR_Z)
                .circle(BUSH_OD / 2).extrude(ID))
        b = b.union(bush.translate((0, 0, 0)))
    for dx in (-SPAR_DX, SPAR_DX):
        hole = (cq.Workplane("XZ").workplane(offset=-OD).center(WING_X + dx, SPAR_Z)
                .circle(SPAR_D / 2 + 0.15).extrude(2 * OD))
        b = b.cut(hole)
    # servo tray: two servos side by side, lying flat, outputs up toward the spar horns
    floor_z = -12.0
    tray = (cq.Workplane("XY").box(WING_END - ELEC_END - 2 * COUPLER_L + 4, 2 * SERVO_W + 6, 2.0)
            .translate((WING_X, 0, floor_z - 1)).intersect(tube(ELEC_END, WING_END, ID + 0.5, 0.01)))
    for s_ in (1, -1):
        tray = tray.cut(cq.Workplane("XY").box(4, 3, 3).translate((WING_X, s_ * (SERVO_W / 2 + 0.5), floor_z - 1)))
    b = b.union(tray)
    # horn clearance windows in the wall around each spar exit
    for s_ in (1, -1):
        b = b.cut(cq.Workplane("XY").box(2 * SPAR_DX + 10, 4, 10).translate((WING_X, s_ * (ID / 2 - 1.5), SPAR_Z - 9)))
    b = b.cut(screw_holes(ELEC_END + COUPLER_L / 2))
    b = b.union(coupler(WING_END))
    return b


def wing_root_horn():
    """Clamp hub on a 4 mm spar with a pushrod arm; M2 pinch screw. One per panel."""
    hub = cq.Workplane("XZ").circle(4.5).circle(SPAR_D / 2 + 0.1).extrude(8)
    arm = cq.Workplane("XY").box(3, 8, 14).translate((0, -4, -9))
    h = hub.union(arm)
    h = h.cut(cq.Workplane("YZ").center(-4, -13).circle(0.8).extrude(5, both=True))   # pushrod Z-bend hole
    h = h.cut(cq.Workplane("XY").box(10, 8, 1.0).translate((0, -4, 4)))               # pinch slit
    return h


def tail_extension():
    b = tube(WING_END, EXT_END, OD, OD - 1.6)
    b = b.cut(screw_holes(WING_END + COUPLER_L / 2))
    b = b.union(coupler(EXT_END))
    return b


def wing_panel_outline():
    """Flat cutting template of one wing panel (3 mm Depron), root at y=0, LE along x.
    Spar line at PIVOT_FRAC chord. Export as DXF."""
    semi = SPAN / 2 - OD / 2
    pts = [(0, 0), (ROOT_C, 0), (TIP_C + (ROOT_C - TIP_C) * PIVOT_FRAC, semi),
           ((ROOT_C - TIP_C) * PIVOT_FRAC, semi)]
    return cq.Workplane("XY").polyline(pts).close()


def vtail_outline():
    pts = [(0, 0), (VT_ROOT_C, 0), (VT_ROOT_C, VT_SPAN), (VT_ROOT_C - VT_TIP_C, VT_SPAN)]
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
    "nose": (nose, PLA, 1),
    "battery_bay": (battery_bay, LWPLA, 1),
    "hatch_cover": (hatch_cover, LWPLA, 1),
    "wing_section": (wing_section, LWPLA, 1),   # bushings: press in 4 mm ID brass tube
    "wing_root_horn": (wing_root_horn, PLA, 2),   # CG reported in the part's own frame
    "electronics_bay": (electronics_bay, LWPLA, 1),
    "tail_extension": (tail_extension, LWPLA, 1),
    "tail": (tail, LWPLA, 1),                    # glue a 1.5 mm CF motor plate on the face
    "guard": (guard, PLA, 1),                     # bench only, not flown
}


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
        if name != "guard":
            total += m
        mat = "PLA" if rho == PLA else "LW-PLA"
        lines.append(f"| {name} | {qty} | {mat} | {v:.1f} | {m:.1f} | {cx:.0f} |")
        cq.exporters.export(shape, str(OUT / f"{name}.stl"), tolerance=0.05, angularTolerance=0.1)
    lines.append(f"| **Total printed (flying)** | | | | **{total:.1f}** | |\n")
    tdir = OUT.parent / "templates"
    tdir.mkdir(exist_ok=True)
    cq.exporters.export(wing_panel_outline(), str(tdir / "wing_panel_x2.dxf"))
    cq.exporters.export(vtail_outline(), str(tdir / "vtail_panel_x2.dxf"))
    lines.append("Foam cutting templates (1:1 DXF): `cad/templates/wing_panel_x2.dxf`, `cad/templates/vtail_panel_x2.dxf`.")
    Path(__file__).with_name("mass_report.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
