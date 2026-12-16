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
XS = res["x_ac"]          # wing pivot x (set by the spacer rings)
NOM = af.WING_SEC_X0 + af.WING_SEC_L / 2
FRONT = XS - (af.ELEC_END + 40.0)         # spacer length in front of the wing section
FOAM_T = 3.0
Z_SPAR = 0.0   # mid-wing


KIND = "A" if cfg.tail == "vtail" else "B"


def wing_panel(sgn):
    """Airfoil foam core + root fairing/hub + flush disc, one half."""
    core = af.wing_core(KIND).translate((XS, af.OD / 2 + af.HUB_L, 0))
    hub = af.wing_root_hub(KIND).translate((XS, af.OD / 2, 0))
    disc = af.pivot_disc().translate((XS, af.OD / 2, 0))
    p = core.union(hub).union(disc)
    return p if sgn > 0 else p.mirror("XZ")


def _tail_core(cr, ct, span, dihedral, sgn):
    c0 = cr + (ct - cr) * af.TAIL_FAIR_L / span
    hinge = af.RUD_HINGE if af.ELECTRONICS == "offshelf" else None
    core = af.tail_core(c0, ct, span - af.TAIL_FAIR_L, hinge).translate((0, af.TAIL_FAIR_L, 0))
    return af._tail_place(core, dihedral, sgn)


def vtail_panel(sgn):
    return _tail_core(af.VT_ROOT_C, af.VT_TIP_C, af.VT_SPAN, af.VT_DIHEDRAL, sgn)


def fin_panel():
    return _tail_core(af.FIN_ROOT_C, af.FIN_TIP_C, af.FIN_H, 90, 1)


def motor_and_prop():
    m = cq.Workplane("YZ").workplane(offset=af.TAIL_END).circle(af.MOTOR_BELL_D / 2).extrude(18)
    hub = cq.Workplane("YZ").workplane(offset=af.TAIL_END + 18).circle(6).extrude(10)
    blade = (cq.Workplane("YZ").workplane(offset=af.PROP_X - 1).rect(af.PROP_D, 11).extrude(2)
             .rotate((af.PROP_X, 0, 0), (af.PROP_X + 1, 0, 0), 12))
    return m.union(hub), blade


def build():
    body = {n: fn() for n, (fn, _, _) in af.PARTS.items()
            if n in ("nose", "battery_bay", "hatch_cover", "electronics_bay", "tail")}
    items = [(s, "#cfd3d6") for s in body.values()]
    items.append((af.wing_section().translate((XS - NOM, 0, 0)), "#cfd3d6"))
    if FRONT > 0:
        items.append((af.tube(af.ELEC_END, af.ELEC_END + FRONT), "#b8bec4"))
    if FRONT < 40:
        items.append((af.tube(XS + 40, af.EXT_END), "#b8bec4"))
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
    if not t:
        return np.zeros((0, 3, 3))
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


if __name__ == "__main__" and len(sys.argv) <= 2:
    main()


def detail():
    """Cut-away of the wing section: pivot frame, two inline servos on their sides, pushrods to the horns
    on the discs; right wing shown unbolted to show the 20 mm flush disc and its 2 screw holes."""
    sec = af.wing_section().translate((XS - NOM, 0, 0)).cut(cq.Workplane("XY").box(400, 200, 100).translate((270, 0, 50 + 2)))
    items = [(sec, "#cfd3d6"), (af.pivot_frame().translate((XS - NOM, 0, 0)), "#4caf50")]
    floor_z = -af.ID / 2 + 3
    zc = floor_z + 3.6 + af.SERVO_W / 2
    for k, sx in enumerate((-25, 25)):
        servo = cq.Workplane("XY").box(af.SERVO_L, af.SERVO_H - 4, af.SERVO_W).translate((XS + sx, -2, zc))
        sgn = 1 if k == 0 else -1
        arm_x = XS + sx + (af.SERVO_L / 2 - 6) * (1 if k == 0 else -1)
        arm = cq.Workplane("XY").box(3, 2, 12).translate((arm_x, sgn * 8, zc - 4))
        horn_y = sgn * (af.OD / 2 - af.DISC_T - 6)
        rod = cq.Workplane("YZ").workplane(offset=min(arm_x, XS)).center(sgn * 8, zc - 8).circle(0.6).extrude(abs(arm_x - XS))
        items += [(servo, "#2d3436"), (arm, "#dfe6e9"), (rod, "#e17055")]
    for sgn in (1, -1):
        disc = af.pivot_disc().translate((XS, af.OD / 2, 0))
        shaft = cq.Workplane("XZ").circle(2.0).extrude(-12).translate((XS, 0, 0)).translate((0, 0, 0))
        ex = 30 if sgn > 0 else 0
        hub = af.wing_root_hub(KIND).translate((XS, af.OD / 2 + ex, 0))
        for shp, col in ((disc, "#fdcb6e"), (hub, "#5aa9e6"), (shaft, "#111111")):
            items.append((shp if sgn > 0 else shp.mirror("XZ"), col))
    fig = plt.figure(figsize=(9, 6.5))
    ax = fig.add_axes([0, 0, 1, 0.93], projection="3d")
    render(items, ax, 30, -125)
    ax.set_xlim(XS - 60, XS + 60)
    ax.set_ylim(-70, 70)
    ax.set_zlim(-35, 25)
    ax.set_box_aspect((120, 140, 60), zoom=1.25)
    fig.suptitle("Wing section cut-away: 20 mm discs (yellow) flush in the body sides on short shafts in the frame (green);\n"
                 "servos on their sides one behind the other, pushrods (red) to the horns on the discs.\n"
                 "Each wing root fairing (blue) covers its disc and bolts on with 2 M2 screws (right wing shown unbolted)", fontsize=10)
    out = HERE / "render_wing_detail.png"
    fig.savefig(out, dpi=130)
    print(out)


if __name__ == "__main__" and len(sys.argv) > 2 and sys.argv[2] == "detail":
    detail()


def interior():
    """Side cut-away of the whole body (near half removed) with every electronic part at its real size,
    the wire runs and the antennas. Labels name the specific parts."""
    import interior as it
    comp, wires = it.components(res["batt"], XS)
    cut = cq.Workplane("XY").box(600, 100, 200).translate((250, -50 - 0.01, 0))
    items = [(s.cut(cut), "#d5d9dc") for s in it.structure(XS).values()]
    items += list(comp.values()) + list(wires.values())
    items.append((af.vtail_mount() if cfg.tail == "vtail" else af.fin_mount(), "#ff9f43"))
    from matplotlib.collections import PolyCollection
    light = np.array([0.3, -0.8, 0.5]); light /= np.linalg.norm(light)
    P, C, D = [], [], []
    for shape, col in items:
        T = tris(shape, 0.4)
        if not len(T):
            continue
        n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
        n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
        shade = 0.5 + 0.5 * np.abs(n @ light)
        base = np.array(matplotlib.colors.to_rgb(col))
        P.append(T[:, :, [0, 2]]); C.append(np.clip(base * shade[:, None], 0, 1)); D.append(T[:, :, 1].min(axis=1))
    P, C, D = np.concatenate(P), np.concatenate(C), np.concatenate(D)
    order = np.argsort(-D)              # far (large y) first, viewer on the -y side
    fig, ax = plt.subplots(figsize=(18, 5.2))
    ax.add_collection(PolyCollection(P[order], facecolors=C[order], edgecolors="none"))
    ax.set_xlim(-5, 490); ax.set_ylim(-62, 100); ax.set_aspect("equal"); ax.axis("off")
    names = sorted(comp, key=lambda k: comp[k][0].val().Center().x)
    for i, name in enumerate(names):
        c = comp[name][0].val().Center()
        up = i % 2 == 0
        zt = (40 + 12 * ((i // 2) % 3)) if up else (-36 - 9 * ((i // 2) % 3))
        ax.plot([c.x, c.x], [c.z, zt], color="#777777", lw=0.6)
        ax.text(c.x, zt + (1.5 if up else -6), name, fontsize=8.5, ha="center")
    fig.suptitle(f"{cfg.name}: interior, near half cut away. Battery x {res['batt']:.0f} mm, wing pivot x {XS:.0f} mm, "
                 f"{res['m']:.0f} g. Red/orange = power and motor wires along the top; antennas: O4 out of the top "
                 "behind the wing, ELRS inside along the floor", fontsize=10)
    out = HERE / f"render_interior_{SETUP}.png"
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    print(out)


if __name__ == "__main__" and len(sys.argv) > 2 and sys.argv[2] == "interior":
    interior()
