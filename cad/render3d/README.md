Detailed renders (three.js, PBR lighting + shadows) -> cad/renders/*.png
1. cqenv/bin/python cad/render3d/export.py   (writes STL parts + manifest to /tmp/r3d; edit OUT path if needed)
2. cd /tmp/r3d && npm i three@0.170.0 && copy index.html, shoot.js, views.json there
3. node shoot.js <outdir>   (headless Chromium via Playwright)

Electronics option: set ELECTRONICS in cad/airframe.py and sizing/budget.py ("offshelf" default, "moteus", "custom"), run cad/airframe.py first.
