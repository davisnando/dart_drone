"""Top and side view of the plane with CG and neutral point, from sizing/budget.py.

Run:  python cad/drawing.py   -> cad/plane_v2.png   (needs matplotlib)
"""
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sizing"))
import budget as b  # noqa: E402

bx, _, _ = b.solve_layout(0.10)
rows = b.resolve_parts(b.WING_X, bx)
total, cg = b.totals(rows)
np_x = b.neutral_point(b.WING_X)[0]

R = b.BODY_OD / 2
L = b.TAIL_END
fig, (top, side) = plt.subplots(2, 1, figsize=(9, 9), gridspec_kw={"height_ratios": [2.2, 1]})

# ---- top view (x along the body to the right, y up)
top.add_patch(plt.Rectangle((0, -R), L, 2 * R, fc="#d9d9d9", ec="k"))
for x in (b.NOSE_END, b.BATT_END, b.ELEC_END, b.WING_END, b.EXT_END):
    top.plot([x, x], [-R, R], "k:", lw=0.6)
semi = b.SPAN / 2
for s in (1, -1):
    le_root = b.WING_X - b.PIVOT_FRAC * b.ROOT_C
    le_tip = b.WING_X - b.PIVOT_FRAC * b.TIP_C
    pts = [(le_root, s * R), (le_root + b.ROOT_C, s * R), (le_tip + b.TIP_C, s * semi), (le_tip, s * semi)]
    top.add_patch(plt.Polygon(pts, fc="#9ecae1", ec="k"))
    top.plot([b.WING_X, b.WING_X], [s * R, s * semi], "b--", lw=1)
    # V-tail in plan view (projected)
    yspan = b.VT_SPAN * math.cos(math.radians(b.TAIL_DIHEDRAL))
    vt = [(b.VT_ROOT_LE, s * R), (b.VT_ROOT_LE + b.VT_ROOT_C, s * R),
          (b.VT_ROOT_LE + b.VT_ROOT_C, s * (R + yspan)), (b.VT_ROOT_LE + b.VT_ROOT_C - b.VT_TIP_C, s * (R + yspan))]
    top.add_patch(plt.Polygon(vt, fc="#fdd0a2", ec="k"))
    el = [(b.VT_ROOT_LE + b.VT_ROOT_C * 0.65, s * R), (b.VT_ROOT_LE + b.VT_ROOT_C, s * R),
          (b.VT_ROOT_LE + b.VT_ROOT_C, s * (R + yspan)), (b.VT_ROOT_LE + b.VT_ROOT_C - b.VT_TIP_C * 0.35, s * (R + yspan))]
    top.add_patch(plt.Polygon(el, fc="#fd8d3c", ec="k", alpha=0.8))
top.plot([b.PROP_X, b.PROP_X], [-63.5, 63.5], "k", lw=3)
top.plot(cg, 0, "o", ms=10, mfc="w", mec="k")
top.plot(cg, 0, "k+", ms=10)
top.plot(np_x, 0, "r^", ms=8)
top.text(cg, -semi * 0.18, f"CG {cg:.0f}", ha="center")
top.text(np_x, semi * 0.14, f"NP {np_x:.0f}", ha="center", color="r")
top.text(b.WING_X + 70, semi - 40, "pivot axis of each\nall-moving wing panel\n(own spar + servo)", ha="left", color="b", fontsize=8)
top.text(b.VT_ROOT_LE + 5, -(R + 200), "V-tail 35° up,\nelevators (orange)\non one servo", ha="left", va="top", fontsize=8)
top.text(b.PROP_X + 8, 70, "5\" pusher\n(swashplateless)", fontsize=8)
top.text(10, R + 6, "camera", fontsize=8)
top.set_title(f"Hand-launched camera plane v2: span {b.SPAN:.0f} mm, wing {b.S*100:.1f} dm², "
              f"{total:.0f} g, motor {b.MOTOR}")
top.set_aspect("equal")
top.set_xlim(-20, 520)
top.set_ylim(-semi - 30, semi + 30)
top.set_xlabel("x from nose tip (mm)")

# ---- side view
side.add_patch(plt.Rectangle((0, -R), L, 2 * R, fc="#d9d9d9", ec="k"))
h = b.VT_SPAN * math.sin(math.radians(b.TAIL_DIHEDRAL))
side.add_patch(plt.Polygon([(b.VT_ROOT_LE, R), (b.VT_ROOT_LE + b.VT_ROOT_C, R),
                            (b.VT_ROOT_LE + b.VT_ROOT_C, R + h), (b.VT_ROOT_LE + b.VT_ROOT_C - b.VT_TIP_C, R + h)],
                           fc="#fdd0a2", ec="k"))
side.plot([b.WING_X - b.PIVOT_FRAC * b.ROOT_C, b.WING_X + (1 - b.PIVOT_FRAC) * b.ROOT_C], [8, 8], "b", lw=3)
side.plot([b.PROP_X, b.PROP_X], [-63.5, 63.5], "k", lw=3)
names = {"Battery 3S": "battery", "FC + FOC": "FC/ESC", "Motor 3": "motor", "Motor 2": "motor", "Camera": "camera"}
for name, m, x, *_ in rows:
    for k, lbl in names.items():
        if name.startswith(k):
            side.plot(x, -R - 8, "kv", ms=5)
            side.text(x, -R - 26, f"{lbl}\n{m:.0f} g", ha="center", fontsize=8, va="top")
side.plot(cg, 0, "o", ms=10, mfc="w", mec="k")
side.plot(cg, 0, "k+", ms=10)
side.set_aspect("equal")
side.set_xlim(-20, 520)
side.set_ylim(-110, R + h + 15)
side.set_xlabel("side view")
fig.tight_layout()
out = Path(__file__).with_name("plane_v2.png")
fig.savefig(out, dpi=130)
print(out)
