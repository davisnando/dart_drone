"""Full assembly of one setup + shaded renders.

Run:  python cad/render.py [A|B]   -> cad/assembly_<setup>.step, cad/render_<setup>.png
Needs: cadquery, matplotlib. Positions (saddle, battery) come from sizing/budget.py.
"""
import math
import sys
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "sizing"))
import airframe as af  # noqa: E402
import budget as bd    # noqa: E402

SETUP = (sys.argv[1] if len(sys.argv) > 1 else "A").upper()
cfg = next(c for c in bd.CONFIGS if c.name.startswith(SETUP))
res = bd.solve(cfg)
XS = res["saddle"]
FOAM_T = 3.0
Z_SPAR = 0.0   # mid-wing


def wing_panel(sgn):
    span, root, tip, le = af.WINGS["straight"]
    y0 = af.OD / 2 + 0.5 + 10
    y1 = span / 2
    pts = [(XS - 0.25 * root, y0), (XS + 0.75 * root, y0), (XS + 0.75 * tip, y1), (XS - 0.25 * tip, y1)]
    p = cq.Workplane("XY").polyline(pts).close().extrude(FOAM_T).translate((0, 0, Z_SPAR - FOAM_T / 2))
    dx = -af.SPAR_DX if sgn > 0 else af.SPAR_DX
    spar = cq.Workplane("XZ").center(XS + dx, Z_SPAR).circle(2.0).extrude(-(y1 * 0.6)).translate((0, -20, 0))
    hub = af.wing_root_hub().translate((XS + dx, af.OD / 2 + 0.5, 0))
    p = p.translate((dx, 0, 0)).union(spar).union(hub)
    return p if sgn > 0 else p.mirror("XZ")


def vtail_panel(sgn):
    pts = [(af.PLUG_X0, 0), (af.PLUG_X0 + af.VT_ROOT_C, 0), (af.PLUG_X0 + af.VT_ROOT_C, af.VT_SPAN),
           (af.PLUG_X0 + af.VT_ROOT_C - af.VT_TIP_C, af.VT_SPAN)]
    p = cq.Workplane("XZ").polyline(pts).close().extrude(FOAM_T / 2, both=True)
    p = p.rotate((0, 0, 0), (1, 0, 0), -sgn * (90 - af.VT_DIHEDRAL)).translate((0, sgn * 6, af.OD / 2 + 4))
    return p


def fin_panel():
    pts = [(af.PLUG_X0, 0), (af.PLUG_X0 + af.FIN_ROOT_C, 0), (af.PLUG_X0 + af.FIN_ROOT_C, af.FIN_H),
           (af.PLUG_X0 + af.FIN_ROOT_C - af.FIN_TIP_C, af.FIN_H)]
    return cq.Workplane("XZ").polyline(pts).close().extrude(FOAM_T / 2, both=True).translate((0, 0, af.OD / 2 + 4))


def motor_and_prop():
    m = cq.Workplane("YZ").workplane(offset=af.TAIL_END).circle(af.MOTOR_BELL_D / 2).extrude(18)
    hub = cq.Workplane("YZ").workplane(offset=af.TAIL_END + 18).circle(6).extrude(10)
    blade = (cq.Workplane("YZ").workplane(offset=af.PROP_X - 1).rect(af.PROP_D, 11).extrude(2)
             .rotate((af.PROP_X, 0, 0), (af.PROP_X + 1, 0, 0), 12))
    return m.union(hub), blade


def build():
    body = {n: fn() for n, (fn, _, _) in af.PARTS.items()
            if n in ("nose", "battery_bay", "hatch_cover", "electronics_bay", "wing_section", "tail")}
    carriage = af.wing_carriage().translate((XS - (af.SLOT_X0 + af.SLOT_X1) / 2, 0, 0))
    items = [(s, "#cfd3d6") for s in body.values()]
    items.append((carriage, "#4caf50"))
    items += [(wing_panel(1), "#5aa9e6"), (wing_panel(-1), "#5aa9e6")]
    if cfg.tail == "vtail":
        items.append((af.vtail_mount(), "#ff9f43"))
        items += [(vtail_panel(1), "#ffbe76"), (vtail_panel(-1), "#ffbe76")]
    else:
        items.append((af.fin_mount(), "#ff9f43"))
        items.append((fin_panel(), "#ffbe76"))
    motor, prop = motor_and_prop()
    items += [(motor, "#555555"), (prop, "#222222")]
    return items


def tris(shape, tol=0.6):
    v, t = shape.val().tessellate(tol, 0.3)
    v = np.array([(p.x, p.y, p.z) for p in v])
    return v[np.array(t)]


def render(items, ax, elev, azim):
    """One collection for all parts so matplotlib depth-sorts across parts."""
    light = np.array([0.4, -0.5, 0.8])
    light /= np.linalg.norm(light)
    allT, allC = [], []
    for shape, col in items:
        T = tris(shape)
        n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
        n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
        shade = 0.45 + 0.55 * np.abs(n @ light)
        base = np.array(matplotlib.colors.to_rgb(col))
        allT.append(T)
        allC.append(np.clip(base[None, :] * shade[:, None], 0, 1))
    ax.add_collection3d(Poly3DCollection(np.concatenate(allT), facecolors=np.concatenate(allC),
                                         edgecolors="none", linewidths=0))
    ax.set_xlim(0, 480)
    ax.set_ylim(-240, 240)
    ax.set_zlim(-90, 150)
    ax.set_box_aspect((480, 480, 240), zoom=1.15)
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()


def main():
    items = build()
    asm = cq.Assembly()
    for i, (s, col) in enumerate(items):
        asm.add(s, name=f"p{i}", color=cq.Color(*matplotlib.colors.to_rgb(col)))
    asm.save(str(HERE / f"assembly_{SETUP}.step"))
    fig = plt.figure(figsize=(14, 6.5))
    ax1 = fig.add_axes([0.0, 0.0, 0.5, 0.92], projection="3d")
    render(items, ax1, 28, -135)
    ax2 = fig.add_axes([0.5, 0.0, 0.5, 0.92], projection="3d")
    render(items, ax2, 15, -55)
    fig.suptitle(f"{cfg.name}: {res['m']:.0f} g, span {cfg.span:.0f} mm, wing pivot at x = {XS:.0f} mm", fontsize=12)
    out = HERE / f"render_{SETUP}.png"
    fig.savefig(out, dpi=130)
    print(out)


if __name__ == "__main__":
    main()


def detail():
    """Cut-away of the wing section: carriage, two inline servos on their sides, horns, pushrods, spars."""
    c0 = (af.SLOT_X0 + af.SLOT_X1) / 2
    sec = af.wing_section().cut(cq.Workplane("XY").box(400, 200, 100).translate((270, 0, 50 + 2)))
    items = [(sec, "#cfd3d6"), (af.wing_carriage().translate((XS - c0, 0, 0)), "#4caf50")]
    floor_z = -af.ID / 2 + 4 + 3
    for k, sx in enumerate((-(af.SERVO_L / 2 + af.SPAR_DX + 6), af.SERVO_L / 2 + af.SPAR_DX + 6)):
        zc = floor_z + 2.4 + af.SERVO_W / 2
        servo = cq.Workplane("XY").box(af.SERVO_L, af.SERVO_H - 4, af.SERVO_W).translate((XS + sx, -2, zc))
        arm_x = XS + sx + (af.SERVO_L / 2 - 6) * (1 if k == 0 else -1)
        arm = cq.Workplane("XY").box(3, 2, 12).translate((arm_x, af.SERVO_H / 2, zc + 4))
        items += [(servo, "#2d3436"), (arm, "#dfe6e9")]
        spar_x = XS + (-af.SPAR_DX if k == 0 else af.SPAR_DX)
        horn = cq.Workplane("XY").box(3, 3, 12).translate((spar_x, af.SERVO_H / 2, -4))
        rod = cq.Workplane("YZ").workplane(offset=min(arm_x, spar_x)).center(af.SERVO_H / 2, zc + 8).circle(0.6).extrude(abs(arm_x - spar_x))
        items += [(horn, "#dfe6e9"), (rod, "#e17055")]
    for sgn, dx in ((1, -af.SPAR_DX), (-1, af.SPAR_DX)):
        y0, y1 = (-20, af.ID / 2 - af.DRUM_L + 8) if sgn > 0 else (-(af.ID / 2 - af.DRUM_L + 8), 20)
        spar = cq.Workplane("XZ").workplane(offset=-y0).center(XS + dx, 0).circle(2.0).extrude(-(y1 - y0))
        items.append((spar, "#111111"))
        ex = 22 if sgn > 0 else 0     # right-hand wing shown pulled off its stub
        drum = af.pivot_drum().translate((XS + dx, af.ID / 2, 0))
        hub = af.wing_root_hub().translate((XS + dx, af.OD / 2 + 0.5 + ex, 0))
        plug = cq.Workplane("XZ").circle(2.0).extrude(af.WING_PLUG_L).translate((XS + dx, af.OD / 2 + 0.5 + ex, 0))
        items.append((drum if sgn > 0 else drum.mirror("XZ"), "#fdcb6e"))
        items.append((plug if sgn > 0 else plug.mirror("XZ"), "#b2bec3"))
        items.append((hub if sgn > 0 else hub.mirror("XZ"), "#5aa9e6"))
    fig = plt.figure(figsize=(9, 6.5))
    ax = fig.add_axes([0, 0, 1, 0.93], projection="3d")
    render(items, ax, 35, -120)
    ax.set_xlim(XS - 60, XS + 60)
    ax.set_ylim(-70, 70)
    ax.set_zlim(-35, 25)
    ax.set_box_aspect((120, 140, 60), zoom=1.25)
    fig.suptitle("Wing section cut-away: carriage (green), servos on their sides one behind the other,\n"
                 "pushrods (red) to the horns on each pivot shaft. Drums (yellow) sit inside the wall, so the body is flush\n"
                 "with the wings off; each wing's steel D-plug (grey) goes in through the slot and a magnet holds it (right wing shown off)", fontsize=10)
    out = HERE / "render_wing_detail.png"
    fig.savefig(out, dpi=130)
    print(out)


if __name__ == "__main__" and len(sys.argv) > 2 and sys.argv[2] == "detail":
    detail()
