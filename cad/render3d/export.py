import sys, json
sys.argv = ["render.py", "A"]
sys.path.insert(0, "/home/user/dart_drone/cad")
import cadquery as cq
import render as R, airframe as af, interior as it
OUT = "/tmp/r3d/parts"
man = []
def add(name, shape, color, group, mat="plastic", rough=0.55, metal=0.0, clip=False):
    p = f"{OUT}/{name}.stl"
    cq.exporters.export(shape, p, tolerance=0.08, angularTolerance=0.08)
    man.append(dict(name=name, file=f"parts/{name}.stl", color=color, group=group, rough=rough, metal=metal, clip=clip))
XS, NOM = R.XS, R.NOM
for n in ("nose", "battery_bay", "hatch_cover", "electronics_bay", "tail"):
    add(n, af.PARTS[n][0](), "#e9ecef", "body", clip=True)
add("wing_section", af.wing_section().translate((XS - NOM, 0, 0)), "#e9ecef", "body", clip=True)
if R.FRONT > 0: add("spacer_front", af.tube(af.ELEC_END, af.ELEC_END + R.FRONT), "#c9ced3", "body", clip=True)
if R.FRONT < 40: add("spacer_back", af.tube(XS + 40, af.EXT_END), "#c9ced3", "body", clip=True)
for sg, tag in ((1, "R"), (-1, "L")):
    m = (lambda s: s) if sg > 0 else (lambda s: s.mirror("XZ"))
    add(f"core_{tag}", m(af.wing_core(R.KIND).translate((XS, af.OD / 2 + af.HUB_L, 0))), "#2f7dd1", f"wing{tag}", rough=0.7)
    add(f"fairing_{tag}", m(af.wing_root_hub(R.KIND).translate((XS, af.OD / 2, 0))), "#1f5fa8", f"wing{tag}", rough=0.45)
    add(f"disc_{tag}", m(af.pivot_disc().translate((XS, af.OD / 2, 0))), "#f2b134", "disc", rough=0.4)
    add(f"shaft_{tag}", m(cq.Workplane("XZ").circle(2.0).extrude(-14).translate((XS, af.OD / 2 - 2, 0))), "#1b1b1b", "mech", rough=0.3, metal=0.2)
add("pivot_frame", af.pivot_frame().translate((XS - NOM, 0, 0)), "#3fa34d", "mech")
add("vtx_tray", af.vtx_tray(), "#3fa34d", "mount")
if af.ELECTRONICS == "custom":
    add("sensor_mount", af.sensor_mount(), "#3fa34d", "mount")
elif af.ELECTRONICS == "moteus":
    add("sensor_mount", af.sensor_mount(), "#3fa34d", "mount")
    add("fc_plate", af.fc_plate(), "#3fa34d", "mount")
    add("moteus_tray", af.moteus_tray(), "#3fa34d", "mount")
else:
    add("fc_plate", af.fc_plate(), "#3fa34d", "mount")
    add("tail_servo_tray", af.tail_servo_tray(), "#3fa34d", "mount")
add("vtail_mount", af.vtail_mount(), "#ff8c1a", "tail")
add("vtail_R", R.vtail_panel(1), "#ffad55", "tail", rough=0.7)
add("vtail_L", R.vtail_panel(-1), "#ffad55", "tail", rough=0.7)
motor, prop = R.motor_and_prop()
add("motor", motor, "#3a3d41", "motor", rough=0.35, metal=0.7)
add("prop", prop, "#141414", "motor", rough=0.4)
comp, wires = it.components(R.res["batt"], XS)
lab = {}
for i, (k, (s, c)) in enumerate(comp.items()):
    add(f"c{i}", s, c, "interior", rough=0.5, metal=0.1)
    bb = s.val().Center(); lab[k] = (bb.x, bb.y, bb.z)
for i, (k, (s, c)) in enumerate(wires.items()):
    add(f"w{i}", s, c, "antenna" if "out of the top" in k else "interior", rough=0.6)
json.dump(dict(parts=man, labels=lab, xs=XS, title=R.cfg.name, mass=R.res["m"]), open("/tmp/r3d/manifest.json", "w"))
print(len(man), XS, R.res["m"])
