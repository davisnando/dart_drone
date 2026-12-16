"""Top views of the three setups (wing saddle position, tail plug-in, CG and neutral point).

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

R = b.R
fig, axes = plt.subplots(1, len(b.CONFIGS), figsize=(11, 5.6), sharey=True)
for ax, c in zip(axes, b.CONFIGS):
    r = b.solve(c)
    g = b.wing_geom(c)
    ax.add_patch(plt.Rectangle((-R, 0), 2 * R, b.TAIL_END, fc="#d9d9d9", ec="k"))
    # pivot positions reachable with the spacer rings (10 mm steps)
    for xp in b.PIVOT_STEPS:
        ax.plot([-R - 4, R + 4], [xp, xp], "g:", lw=0.8)
    xs = r["x_ac"]
    ax.add_patch(plt.Rectangle((-R + 3, xs - b.SADDLE_L / 2), 2 * R - 6, b.SADDLE_L, fc="#74c476", ec="k", alpha=0.7))
    front = xs - b.SADDLE_RANGE[0]
    if front > 0:
        ax.add_patch(plt.Rectangle((-R + 3, b.ELEC_END), 2 * R - 6, front, fc="#bdbdbd", ec="k", hatch="//"))
    if b.SPACER_TOTAL - front > 0:
        ax.add_patch(plt.Rectangle((-R + 3, xs + b.SADDLE_L / 2), 2 * R - 6, b.SPACER_TOTAL - front, fc="#bdbdbd", ec="k", hatch="//"))
    # wing halves: root LE so that the root quarter chord sits on the saddle centre
    t_le = g["t_le"]
    semi = c.span / 2
    le_root = xs - 0.25 * c.root_c - R * t_le
    for s in (1, -1):
        y0, y1 = R, semi
        pts = [(s * y0, le_root + y0 * t_le), (s * y0, le_root + y0 * t_le + c.root_c),
               (s * y1, le_root + y1 * t_le + c.tip_c), (s * y1, le_root + y1 * t_le)]
        ax.add_patch(plt.Polygon(pts, fc="#9ecae1", ec="k"))
        ax.plot([s * y0, s * y1], [xs, xs + (y1 - y0) * g["t_c4"]], "b--", lw=1)
    if c.tail == "vtail":
        yspan = b.VT_SPAN * math.cos(math.radians(b.VT_DIHEDRAL))
        for s in (1, -1):
            ax.add_patch(plt.Polygon([(s * R, b.VT_ROOT_LE), (s * R, b.VT_ROOT_LE + b.VT_ROOT_C),
                                      (s * (R + yspan), b.VT_ROOT_LE + b.VT_ROOT_C),
                                      (s * (R + yspan), b.VT_ROOT_LE + b.VT_ROOT_C - b.VT_TIP_C)], fc="#fdd0a2", ec="k"))
    else:
        ax.plot([0, 0], [b.FIN_ROOT_LE, b.FIN_ROOT_LE + b.FIN_ROOT_C], color="#e6550d", lw=4)
        ax.text(8, b.FIN_ROOT_LE + 40, "fin", color="#e6550d")
    ax.plot([-63.5, 63.5], [b.PROP_X, b.PROP_X], "k", lw=3)
    ax.plot(0, r["cg"], "o", ms=10, mfc="w", mec="k")
    ax.plot(0, r["cg"], "k+", ms=10)
    ax.plot(0, r["np"], "r^", ms=7)
    ax.text(-semi + 10, r["cg"], f"CG {r['cg']:.0f}", va="center", fontsize=8)
    ax.text(-semi + 10, r["np"] + 14, f"NP {r['np']:.0f}", color="r", va="center", fontsize=8)
    ax.text(R + 6, xs - 30, f"wing section\npivot x = {xs:.0f}\n{front:.0f} mm spacers in front", color="g", fontsize=8)
    ax.set_title(f"{c.name}\n{r['m']:.0f} g, {g['S']*100:.1f} dm², SM {r['sm']*100:.0f}%", fontsize=10)
    ax.set_aspect("equal")
    ax.set_xlim(-semi - 20, semi + 20)
    ax.set_ylim(500, -20)
    ax.set_xlabel("y (mm)")
axes[0].set_ylabel("x from nose tip (mm)")
fig.suptitle("Wing section (green) between spacer rings (hatched; dotted = 10 mm pivot steps), plug-in tail; dashed = pivot axis of each wing half", fontsize=11)
fig.tight_layout()
out = Path(__file__).with_name("plane_v2.png")
fig.savefig(out, dpi=120)
print(out)
