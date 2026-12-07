# Project 05 · Vehicle steering and lane-change tracking

Project 05 adds the rear-axle kinematic bicycle and pure pursuit to the Applied Control Engineering sequence. The two interactive runs show a fixed-steering arc and a lane change with three lookahead distances. The technical report includes the original diagrams and all eleven notebook photographs, with corrections in the captions.

[Dashboard source](../../apps/control-lab/dist/vehicle-steering.html) · [Web report source](../../apps/control-lab/dist/vehicle-steering-report.html) · [Technical report](TECHNICAL_REPORT.md)

```sh
node apps/control-lab/scripts/export-steering.mjs
npm --prefix apps/control-lab run build
python3 -m http.server 4173 --directory apps/control-lab/dist
```

Use the Project 05 card on the local home page or open `/vehicle-steering.html` directly. The Vercel clean routes are `/vehicle-steering` and `/vehicle-steering-report`. Node 20 or later runs the export and checks. The browser needs no package install. The supplied [offline reference script](reference/simulate.py) uses NumPy and Matplotlib and expects sibling `figures/` and `reference/` directories as in the original handoff. Run it in a separate copy of that layout to preserve the [supplied CSV](../../apps/control-lab/dist/assets/steering/lane-change-reference.csv).

The build calls `validate-steering.mjs` to check the geometry, mirrored and straight motion, timestep reduction, signed target example, lane joins and all supplied trace channels. The interactive CSV download exports the currently selected run.
