# Verification record

| Requirement | Evidence | Result |
|---|---|---|
| Force balance, quadratic drag, position independence, exact Euler rows | `make vehicle-test` | 28 passed, including named python-control update and output parity |
| End states, grade event ordering, traction and power ceiling, no-reverse boundary, terminal nulls | `make vehicle-test` | Passed |
| Local scenario CSVs, metadata, plots and independent JS execution | `make vehicle-results`, `make vehicle-parity` | Nine simulations exported. 9,415 samples compared across nine presets and two custom cases |
| Existing projects | `make test`, application validators | 65 Python tests passed. Both train validators passed |
| Dashboard | Chrome desktop and 390 px viewport | Nine preset checks, home/report navigation, grade-event scrub, sample selection, playback, comparison, instantaneous actuator, invalid input handling, and custom CSV/JSON downloads passed |
| Handwritten originals | `sha256sum -c SHA256SUMS` in docs/handwritten | Twelve supplied photographs preserved, with corrected captions in both report paths |
| Exported animations | Pillow decode and visual review of initial, event or midpoint, and terminal frames | Four 1280 × 720 GIFs, 108–109 frames each, each below 1 MB |
| Clean URL paths | Local static emulation of current `cleanUrls` configuration | Both routes returned the expected page. Native Vercel preview attempted to use Yarn, which is unavailable in this environment |
| Hosted checks | Scoped workflow supplied | Hosted CI and production deployment have not been run |

## Selected computed outcomes

| ID | Final speed (m/s) | Final speed error (m/s) | Peak wheel power (kW) |
|---|---:|---:|---:|
| E01 | 71.601775 | Informational reference | 286.407 |
| E02 | 78.602523 | Informational reference | 314.410 |
| E03 | 55.225395 | Informational reference | 314.411 |
| E04 | 25.640049 | Informational reference | 51.280 |
| E05 | 24.999998 | +0.000002 | 71.611 |
| E06 | 22.553611 | +2.446389 | 67.170 |
| E07 | 25.000000 | 0.000000 | 75.632 |
| E08 | 43.747779 | Informational reference | 100.000 |
| E09 | 74.692600 | Informational reference | 298.770 |

The ideal rows deliberately bypass the configured upper limits. E08 reached 100000 W to floating-point tolerance. Compare E06 and E07 at the same initial state, grade event, solver step and traction limits.
