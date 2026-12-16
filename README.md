# dart_drone → hand-launched camera plane (v2)

A small hand-launched camera plane (hobby/DIY): the dart's 46 mm body with two independent all-moving wing halves mid-wing, each bolted with 2 screws to a 20 mm disc flush in the body side (straight 600 mm wing, x set by spacer rings), a plug-in tail (V-tail or fin only),
and a swashplateless pusher prop (FOC torque modulation tilts the thrust). Under 250 g. Link loss → circle, RTL, then a
motor-off glide-down. Camera platform only.

The earlier wingless tube-launched dart (v1) is stopped; see `docs/requirements.md`.

- `docs/requirements.md` - requirements v2
- `sizing/budget.py` → `sizing/BUDGET.md` - wing/tail sizing, stability, glide, power, mass and CG
- `cad/airframe.py` → `cad/stl/`, `cad/templates/` (planform + hot-wire airfoil DXFs), `cad/airfoil.py` (sections), `cad/drawing.py` → `cad/plane_v2.png`, `cad/render.py A|B` → `cad/render_*.png` + `cad/assembly_*.step`
- `docs/failsafe.md`, `docs/firmware.md`, `docs/build.md`, `docs/bom.md`, `docs/bench_test.md`, `docs/plan.md`
