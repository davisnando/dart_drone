"""Interior layout: every electronic part as a block at its real size, placed in the body, with the main
wire runs and antennas. Checks each block against the printed parts for clashes.

Run:  python cad/interior.py [A|B]   -> prints the clash check; cad/render.py A interior draws it.
Sizes are datasheet values (see docs/bom.md); positions are the design intent, battery x from sizing/budget.py.
"""
import sys
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "sizing"))
import airframe as af  # noqa: E402

# [spec] datasheet sizes, mm: (L along x, W along y, H along z)
CAMERA = (16.5, 13.44, 12.36)       # DJI O4 Air Unit camera module
VTX = (30.0, 30.0, 6.0)             # DJI O4 Air Unit transmission module, flat above the FC
PACK = (57.0, 30.0, 17.0)           # 3S 450 mAh LiPo, XT30 (e.g. GNB/Tattu 450 3S class; Nando 00:03)
XT30 = (16.0, 10.0, 5.5)            # XT30 pair + lead bend
GPS = (15.0, 15.0, 5.2)             # HGLRC M100 Mini (M10), glued under the hatch cover, sky up
RX = (13.0, 11.0, 3.0)              # RadioMaster RP1 V2 (ELRS 2.4 GHz), under the FC
FC = (40.0, 40.0, 6.0)              # Nando's STM32F405 FC + FOC ESC, 1.6 mm board + parts, on the rails at z = 0
CUSTOM = af.ELECTRONICS == "custom"
MOTEUS = af.ELECTRONICS == "moteus"
SENSOR_D, SENSOR_T = 20.0, 3.0      # Nando's motor angle sensor board, behind the motor face [guess]
SERVO = (af.SERVO_L, af.SERVO_H, af.SERVO_W)   # KST X06 V6: 20 x 7 x 16.6 case, on its side, shaft along y


def box(size, x, y, z):
    return cq.Workplane("XY").box(*size).translate((x, y, z))


def rod(p0, p1, d):
    v0, v1 = cq.Vector(*p0), cq.Vector(*p1)
    return cq.Workplane("XY").add(cq.Solid.makeCylinder(d / 2, (v1 - v0).Length, v0, (v1 - v0).normalized()))


def components(batt_x, pivot_x):
    floor_z = -af.PACK_H / 2 - 1.0
    fc_x = (af.BATT_END + af.ELEC_END) / 2
    sz = -af.ID / 2 + 3 + 3.6 + af.SERVO_W / 2
    top = 15.5   # wire run along the top inside: clear of the servos, frame and discs
    c = {
        "camera (O4)": (box(CAMERA, af.WALL + CAMERA[0] / 2 + 0.5, 0, 0), "#2d3436"),
        "battery 3S 450": (box(PACK, batt_x, 0, floor_z + PACK[2] / 2), "#e84393"),
        "XT30": ((box(XT30, batt_x + PACK[0] / 2 + XT30[0] / 2 + 1, 0, floor_z + 4) if CUSTOM else
                  box(XT30, batt_x + 16, 0, floor_z + PACK[2] + XT30[2] / 2 + 0.3)), "#fdcb6e"),
        "GPS M100 Mini": (box(GPS, (af.NOSE_END + af.BATT_END) / 2, 0, (af.ID / 2 - 9 ** 2 / af.ID) - 1.0 - GPS[2] / 2), "#00b894"),
        **({"FC + FOC ESC": (box((FC[0], FC[1], af.PCB_T), fc_x, 0, 0).union(box((FC[0] - 2, FC[1] - 8, FC[2]), fc_x, 0, 0.5)), "#0984e3")}
           if CUSTOM else
           {"FC Matek H743-MINI V3": (box(af.MINI_FC, fc_x - 3, 0, -0.8 - 3 - 0.8).union(box((34, 24, 3.5), fc_x - 3, 0, -0.8 - 3 - 1.6 - 1.75)), "#0984e3"),
            "moteus-c1": (box(af.MOTEUS, af.MOTEUS_X, 0, -af.MOTEUS[2] / 2 - 4.5 + 0.8 + 2.5 + af.MOTEUS[2] / 2), "#1e3799")}
           if MOTEUS else
           {"FC Matek F405-miniTE": (box(af.MINI_FC, fc_x - 3, 0, -0.8 - 3 - 0.8).union(box((26, 24, 3.5), fc_x - 3, 0, -0.8 - 3 - 1.6 - 1.75)), "#0984e3"),
            "ESC 30 A": (box(af.ESC_BOX, af.EXT_END + 42, 0, -af.ID / 2 + 4 + af.ESC_BOX[2] / 2), "#1e3799"),
            "ruddervator servo L": (box(af.RUD_SERVO, af.RUD_X, -7.5, -af.ID / 2 + 6 + 0.8 + af.RUD_SERVO[2] / 2), "#2d3436"),
            "ruddervator servo R": (box(af.RUD_SERVO, af.RUD_X, 7.5, -af.ID / 2 + 6 + 0.8 + af.RUD_SERVO[2] / 2), "#2d3436")}),
        "O4 transmission module": (box(VTX, fc_x, 0, af.TRAY_Z + af.TRAY_T / 2 + VTX[2] / 2), "#636e72"),
        "ELRS RP1 V2": ((box(RX, fc_x + 8, 0, -af.ID / 2 + 16 - RX[2] / 2) if CUSTOM else box(RX, fc_x + 6, 0, 0.8 + RX[2] / 2 + 0.2)), "#6c5ce7"),
        "servo L (KST X06)": (box(SERVO, pivot_x - 25, -2, sz), "#2d3436"),
        "servo R (KST X06)": (box(SERVO, pivot_x + 25, -2, sz), "#2d3436"),
    }
    if CUSTOM or MOTEUS:
        c["angle sensor" if CUSTOM else "AS5047P encoder"] = (cq.Workplane("YZ").workplane(offset=af.TAIL_END - af.MOUNT_T - SENSOR_T - 3)
                             .circle(SENSOR_D / 2 if CUSTOM else 8.0).extrude(SENSOR_T), "#00cec9")
    wires = {
        "battery lead": (rod((batt_x + PACK[0] / 2 + XT30[0] + 1, 0, floor_z + 4), (fc_x - 20, 0, -1.5), 4.0 if CUSTOM else 2.0), "#d63031"),
        **({"motor phases + sensor cable": (rod((fc_x + 20, 0, top - 2), (af.TAIL_END - af.MOUNT_T - SENSOR_T - 4, 0, top - 6), 5.0), "#e17055")}
           if CUSTOM else
           {"power riser": (rod((batt_x + 24, 0, floor_z + PACK[2] + 2.5), (af.BATT_END - 4, 11, 12), 3.0), "#d63031"),
            "power to moteus (top run)": (rod((af.BATT_END - 4, 11, 12), (af.MOTEUS_X - 14, 11, 12), 3.0), "#d63031"),
            "CAN + encoder SPI": (rod((fc_x + 12, -4, top - 1), (af.TAIL_END - af.MOUNT_T - SENSOR_T - 4, -4, 8), 1.8), "#fab1a0"),
            "motor phases": (rod((af.MOTEUS_X + 18, 0, -2), (af.TAIL_END - af.MOUNT_T - 2, 0, -5), 3.0), "#e17055")}
           if MOTEUS else
           {"ESC power riser": (rod((batt_x + 24, 0, floor_z + PACK[2] + 2.5), (af.BATT_END - 4, 11, 12), 3.0), "#d63031"),
            "ESC power (top run)": (rod((af.BATT_END - 4, 11, 12), (af.EXT_END + 28, 11, 12), 3.0), "#d63031"),
            "ESC power drop": (rod((af.EXT_END + 28, 11, 12), (af.EXT_END + 31, 3, -15), 3.0), "#d63031"),
            "motor phases": (rod((af.EXT_END + 54, 0, -15), (af.TAIL_END - af.MOUNT_T - 2, 0, -5), 3.0), "#e17055"),
            "ESC signal + ruddervator leads": (rod((fc_x + 12, 0, top - 1), (af.RUD_X + 6, 0, top - 4), 2.0), "#fab1a0")}),
        "camera cable": (rod((af.WALL + CAMERA[0] + 1, 0, 6), (fc_x - 15, 0, 13), 2.0), "#b2bec3"),
        "GPS lead": (rod((af.BATT_END - 20, 0, 15.5), (fc_x - 15, 0, 9), 1.5), "#00b894"),
        "servo leads": (rod((pivot_x - 25, 0, top + 1), (fc_x + 18, 0, top + 1), 2.5), "#fab1a0"),
        "O4 antenna (80 mm, out of the top behind the wing)":
            (rod((af.ANT_X, 0, af.OD / 2 - 2), (af.ANT_X + 30, 0, af.OD / 2 + 70), 1.5), "#2d3436"),
        "O4 coax": (rod((fc_x + 12, 4, 10), (af.ANT_X, 4, af.OD / 2 - 4), 1.2), "#636e72"),
        "ELRS T-antenna (inside, along the floor)": (rod((af.BATT_END + 11, 9, -af.ID / 2 + 2.4), (af.ELEC_END - 11, 9, -af.ID / 2 + 2.4), 1.2), "#a29bfe"),
    }
    return c, wires


def structure(pivot_x):
    nom = af.WING_SEC_X0 + af.WING_SEC_L / 2
    front = pivot_x - (af.ELEC_END + 40.0)
    s = {n: af.PARTS[n][0]() for n in ("nose", "battery_bay", "hatch_cover", "electronics_bay", "tail")}
    s["wing_section"] = af.wing_section().translate((pivot_x - nom, 0, 0))
    s["pivot_frame"] = af.pivot_frame().translate((pivot_x - nom, 0, 0))
    s["vtx_tray"] = af.vtx_tray()
    if CUSTOM:
        s["sensor_mount"] = af.sensor_mount()
    elif MOTEUS:
        s["sensor_mount"] = af.sensor_mount()
        s["fc_plate"] = af.fc_plate()
        s["moteus_tray"] = af.moteus_tray()
    else:
        s["fc_plate"] = af.fc_plate()
        s["tail_servo_tray"] = af.tail_servo_tray()
    for sg in (1, -1):
        d = af.pivot_disc().translate((pivot_x, af.OD / 2, 0))
        s[f"disc{sg}"] = d if sg > 0 else d.mirror("XZ")
    if front > 0:
        s["spacers front"] = af.tube(af.ELEC_END, af.ELEC_END + front)
    if front < 40:
        s["spacers back"] = af.tube(pivot_x + 40, af.EXT_END)
    return s


def clashes(batt_x, pivot_x, tol=1.0):
    comp, wires = components(batt_x, pivot_x)
    st = structure(pivot_x)
    out = []
    items = list(comp.items()) + [(k, v) for k, v in wires.items() if "out of the top" not in k]
    for name, (shape, _) in items:
        for sn, s in st.items():
            v = shape.intersect(s).val().Volume() if shape.val().BoundingBox().xmax > s.val().BoundingBox().xmin else 0
            if v > tol:
                out.append((name, sn, v))
    names = list(comp)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            v = comp[a][0].intersect(comp[b][0]).val().Volume()
            if v > tol:
                out.append((a, b, v))
    return out


if __name__ == "__main__":
    import budget as bd
    setup = (sys.argv[1] if len(sys.argv) > 1 else "A").upper()
    cfg = next(c for c in bd.CONFIGS if c.name.startswith(setup))
    r = bd.solve(cfg)
    res = clashes(r["batt"], r["x_ac"])
    print(f"setup {setup}: battery x {r['batt']:.0f}, pivot x {r['x_ac']:.0f}")
    for a, b, v in res:
        print(f"CLASH {a} <-> {b}: {v:.0f} mm3")
    print("no clashes" if not res else f"{len(res)} clashes")
