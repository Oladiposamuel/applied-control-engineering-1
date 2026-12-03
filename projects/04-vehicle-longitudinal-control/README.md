# Project 04 · Vehicle longitudinal dynamics and control

An educational forward-motion model for an electric vehicle climbing a prescribed incline. Explore fixed traction, fixed feedforward + P, grade-aware feedforward + P, and force and wheel-power limits. The learner supplied the handwritten derivations. Implementation and verification were AI-assisted.

![Simulated fixed and grade-aware feedforward traces from the same uphill grade change](results/animations/03_feedforward_comparison.gif)

[Technical report](TECHNICAL_REPORT.md) · [Handwritten evidence](docs/handwritten/README.md) · [Architecture](docs/architecture.md) · [Verification](docs/verification.md)

## Reproduce

From the repository root with Python 3.12 and Node 22:

```bash
.venv/bin/python -m pip install -r projects/04-vehicle-longitudinal-control/requirements.txt
make vehicle-test vehicle-results vehicle-animations vehicle-parity
python3 -m http.server 4173 --directory apps/control-lab/dist
```

Open `http://localhost:4173/vehicle-control.html` for the interactive lab. The deployment routes use the existing Vercel clean-URL configuration.

| Run | Exercise | Upper limits |
|---|---|---|
| E01 | Initial uphill acceleration | Off |
| E02 | Constant-force speed equilibrium | Off |
| E03 | Step from 5° to 10° at old equilibrium | Off |
| E04 | Four handwritten Forward Euler updates | Off |
| E05 | Fixed feedforward + P from 22 m/s | On |
| E06/E07 | Fixed versus grade-aware at a 5° → 10° step | On |
| E08/E09 | Power-limited versus ideal from 40 m/s | On / off |

`src/vehicle` contains the model and export tools. `configs` specifies the runs, `tests` checks the mathematics, `results` holds deterministic CSV/JSON and visuals, and `docs` preserves provenance. The [report](TECHNICAL_REPORT.md) gives the equations, computed results and limitations.
