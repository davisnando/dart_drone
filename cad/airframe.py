"""Parametric test airframe (step 2: non-folding) for the tube dart drone.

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
NOSE_END = 75.0      # nose: camera + fin servos
BATT_END = 155.0     # battery bay: 2x 18650 side by side
ELEC_END = 240.0     # electronics: 40x40 FC/ESC lengthwise, RX, GPS
TAIL_END = 305.0     # tail: motor mount face

# camera: DJI O4 Air Unit camera module 13.44 x 12.36 x 16.50 mm [spec]
CAM_W, CAM_H, CAM_D = 13.6, 12.6, 16.5
NOSE_TIP_D = 20.0    # flat nose face that holds the camera window

# fin servos: generic 4 g micro servo body [guess: check the chosen servo]
SERVO_L, SERVO_W, SERVO_H = 22.0, 10.0, 17.0   # length along x, width, height (base to spline)
FIN_X = 58.0         # fin hinge line station
FIN_SPAN, FIN_CHORD, FIN_T = 40.0, 40.0, 1.6    # 40x40 decided; 1.6 mm printed plate

# battery: 18650 cells
CELL_D, CELL_L = 18.6, 65.5

# board: 40x40 FC/ESC, 1.6 mm PCB, mounted lengthwise on the centre plane
PCB_W, PCB_T = 40.0, 1.6
RAIL_SLOT = PCB_T + 0.3

# motor: standard 5" quad motor (2207/2306 class), M3 on 16x16 [est; Nando to confirm model]
MOTOR_PATTERN = 16.0
MOTOR_CENTER_HOLE = 8.0
M3_CLEAR = 3.2
MOUNT_T = 3.0

# prop guard for bench/tether (5" prop = 127 mm)
PROP_D = 127.0
GUARD_D = PROP_D + 12.0
GUARD_RING_W, GUARD_RING_T = 6.0, 1.6
PROP_X = 328.0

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
    # servo cradle: two servos back to back on the y axis, outputs pointing outward (+y / -y)
    cradle = (cq.Workplane("XY").box(SERVO_L + 4, 2 * SERVO_H, SERVO_W + 4)
              .translate((FIN_X, 0, 0)))
    pocket = cq.Workplane("XY").box(SERVO_L, 2 * SERVO_H + 0.4, SERVO_W).translate((FIN_X, 0, 0))
    cradle = cradle.cut(pocket).intersect(tube(0, NOSE_END, ID + 0.5, 0.01))
    body = body.union(cradle)
    # fin shaft / horn holes through the wall
    for s in (1, -1):
        h = (cq.Workplane("XZ").workplane(offset=0).center(FIN_X, 0).circle(4.0)
             .extrude(-s * (OD / 2 + 1)))
        body = body.cut(h)
    body = body.union(coupler(NOSE_END))
    return body


def battery_bay():
    b = tube(NOSE_END, BATT_END)
    # cell cradle ribs: two saddles holding the cells side by side along y, centred on z=0
    for x in (NOSE_END + 12, BATT_END - 12):
        rib = cq.Workplane("YZ").workplane(offset=x).circle(ID / 2).extrude(3)
        for s in (1, -1):
            rib = rib.cut(cq.Workplane("YZ").workplane(offset=x - 1).center(s * CELL_D / 2, 0)
                          .circle(CELL_D / 2 + 0.2).extrude(5))
        # wire pass
        rib = rib.cut(cq.Workplane("YZ").workplane(offset=x - 1).center(0, ID / 2 - 3).rect(14, 5).extrude(5))
        rib = rib.cut(cq.Workplane("YZ").workplane(offset=x - 1).center(0, -(ID / 2 - 3)).rect(14, 5).extrude(5))
        b = b.union(rib)
    b = b.cut(screw_holes(NOSE_END + COUPLER_L / 2))
    # battery hatch: 50 x 24 opening on top, closed by a printed cover with tape/strap
    hatch = cq.Workplane("XY").box(CELL_L - 15, 26, OD).translate(((NOSE_END + BATT_END) / 2, 0, OD / 2))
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
    for x in (BATT_END + 25, BATT_END + 45, BATT_END + 65):
        b = b.cut(cq.Workplane("XY").box(12, 8, OD).translate((x, 0, -OD / 2)))
    b = b.union(coupler(ELEC_END))
    return b


def tail():
    # tail tapers to the motor: full OD to ~30 mm at the motor face
    L = TAIL_END - ELEC_END
    prof = (cq.Workplane("XY").moveTo(ELEC_END, 0).lineTo(ELEC_END, OD / 2)
            .lineTo(ELEC_END + 25, OD / 2)
            .spline([(TAIL_END - 15, 18.0), (TAIL_END, 15.0)], includeCurrent=True)
            .lineTo(TAIL_END, 0).close())
    outer = prof.revolve(360, (0, 0, 0), (1, 0, 0))
    inner = (cq.Workplane("XY").moveTo(ELEC_END - 1, 0).lineTo(ELEC_END - 1, ID / 2)
             .lineTo(ELEC_END + 25, ID / 2)
             .spline([(TAIL_END - 15, 18.0 - WALL), (TAIL_END - MOUNT_T, 15.0 - WALL)], includeCurrent=True)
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
    t = t.cut(cq.Workplane("YZ").workplane(offset=TAIL_END - MOUNT_T - 0.5).center(0, 0).rect(3, 12).extrude(MOUNT_T + 1))
    t = t.cut(screw_holes(ELEC_END + COUPLER_L / 2))
    # three bosses for the guard struts
    for i in range(3):
        a = math.radians(90 + i * 120)
        boss = (cq.Workplane("YZ").workplane(offset=ELEC_END + 14)
                .center((OD / 2 - 2) * math.cos(a), (OD / 2 - 2) * math.sin(a)).circle(3.0).extrude(10))
        hole = (cq.Workplane("YZ").workplane(offset=ELEC_END + 13)
                .center((OD / 2 - 2) * math.cos(a), (OD / 2 - 2) * math.sin(a)).circle(M2_TAP / 2).extrude(12))
        t = t.union(boss.intersect(tube(ELEC_END, TAIL_END, OD, 0.01))).cut(hole)
    return t


def guard():
    """Bench/tether prop guard: ring at the prop plane on 3 struts from the tail bosses."""
    ring = (cq.Workplane("YZ").workplane(offset=PROP_X - GUARD_RING_W / 2)
            .circle(GUARD_D / 2).circle(GUARD_D / 2 - GUARD_RING_T).extrude(GUARD_RING_W))
    g = ring
    for i in range(3):
        a = math.radians(90 + i * 120)
        r0 = OD / 2 - 2
        p0 = cq.Vector(ELEC_END + 19, r0 * math.cos(a), r0 * math.sin(a))
        p1 = cq.Vector(PROP_X, (GUARD_D / 2 - 1) * math.cos(a), (GUARD_D / 2 - 1) * math.sin(a))
        d = p1 - p0
        strut = (cq.Workplane(cq.Plane(origin=p0, xDir=d.cross(cq.Vector(1, 0, 0)).normalized()
                                       if abs(d.normalized().x) < 0.99 else cq.Vector(0, 1, 0),
                                       normal=d.normalized()))
                 .rect(4.0, 2.4).extrude(d.Length))
        g = g.union(strut)
    return g


def fin():
    """40x40 all-moving fin, root at the body wall, hub boss for a servo horn screw."""
    f = (cq.Workplane("XY").polyline([(-FIN_CHORD * 0.35, 0), (FIN_CHORD * 0.65, 0),
                                      (FIN_CHORD * 0.45, FIN_SPAN), (-FIN_CHORD * 0.15, FIN_SPAN)]).close()
         .extrude(FIN_T).translate((0, 0, -FIN_T / 2)))
    hub = cq.Workplane("XZ").circle(3.5).extrude(-6).translate((0, -4, 0))
    f = f.union(hub).cut(cq.Workplane("XZ").circle(1.0).extrude(-12).translate((0, -6, 0)))
    return f


PARTS = {
    "nose": (nose, (0 + NOSE_END) / 2 * 0.7, PLA),
    "battery_bay": (battery_bay, (NOSE_END + BATT_END) / 2, LWPLA),
    "electronics_bay": (electronics_bay, (BATT_END + ELEC_END) / 2, LWPLA),
    "tail": (tail, (ELEC_END + TAIL_END) / 2, PLA),
    "guard": (guard, PROP_X - 10, PLA),
    "fin": (fin, FIN_X, PLA),  # CG reported in the fin's own frame
}


def main():
    OUT.mkdir(exist_ok=True)
    lines = ["# Printed parts: mass and CG check\n",
             "Generated by `cad/airframe.py`. Volumes from CAD; densities PLA 1.24, LW-PLA 0.75 g/cm³ [est].\n",
             "| Part | Qty | Material | Volume (cm³) | Mass (g) | CG x (mm) |", "|---|---:|---|---:|---:|---:|"]
    total = 0
    for name, (fn, _, rho) in PARTS.items():
        shape = fn()
        qty = 2 if name == "fin" else 1
        v = shape.val().Volume() / 1000
        cx = shape.val().Center().x
        m = v * rho * qty
        total += m
        mat = "PLA" if rho == PLA else "LW-PLA"
        lines.append(f"| {name} | {qty} | {mat} | {v:.1f} | {m:.1f} | {cx:.0f} |")
        cq.exporters.export(shape, str(OUT / f"{name}.stl"), tolerance=0.05, angularTolerance=0.1)
    lines.append(f"| **Total printed** | | | | **{total:.1f}** | |\n")
    Path(__file__).with_name("mass_report.md").write_text("\n".join(lines))
    print("\n".join(lines))


if __name__ == "__main__":
    main()
