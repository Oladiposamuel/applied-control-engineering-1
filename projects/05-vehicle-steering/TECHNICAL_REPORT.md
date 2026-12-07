# Vehicle steering and lane-change tracking

[Interactive demo source](../../apps/control-lab/dist/vehicle-steering.html) · [Full web report and notebook gallery](../../apps/control-lab/dist/vehicle-steering-report.html)

## Fixed steering

The state is the rear axle in the global plane, $(X,Y,\psi)$. Positive yaw and steering turn left. With $L=2.7$ m, $v=5$ m/s and $\delta=10°$, the rear axle turns about a radius $L/\tan\delta = 15.312$ m at $\omega=v\tan\delta/L=0.326531$ rad/s. The front axle is one wheelbase along heading $\psi$ and the front wheel points at $\psi+\delta$.

The time derivatives are $v\cos\psi$, $v\sin\psi$, and $\omega$. With constant steering from the origin the analytical position is $[R\sin(\omega t),R(1-\cos(\omega t))]$. The 1 s exact endpoint is (4.911620, 0.809101) m. At a 0.1 s timestep Forward Euler ends at (4.924394, 0.728839) m. Euler’s first update holds the initial zero heading for its derivative evaluation, giving zero lateral displacement. The analytical curve turns continuously.

![One-second calculated arc comparison](../../apps/control-lab/dist/assets/steering/computed-turn.svg)

## Pure pursuit and the assigned lane change

For rear axle (4, 2) m, target (9, 2) m and heading −5°, the relative bearing is +5°. The 5 m chord and lateral displacement $y_t=d\sin\alpha$ give $d^2=2Ry_t$ and $\delta=\arctan(2Ly_t/d^2)\approx+5.38°$. The radius is about 28.68 m. Wheelbase, chord and arc length describe distinct geometry.

The reproducing scenario chooses a 3.5 m lane displacement between X = 10 and 40 m. The assigned quintic $3.5(10u^3-15u^4+6u^5)$ uses $u=\mathrm{clamp}((X-10)/30,0,1)$. It joins straight segments with zero first and second derivatives. The solver takes 600 old-state Euler updates at 0.02 s, storing both endpoints. At each sample it searches forward from the last closest reference sample and bisects the first segment intersecting the Euclidean lookahead circle. Heading error uses the centred-difference tangent and cross-track error uses its left normal.

![Computed lookahead comparison, lateral axis enlarged](../../apps/control-lab/dist/assets/steering/computed-lane.svg)

| Lookahead | Peak absolute cross-track (m) | RMS cross-track (m) | Peak absolute steer (°) |
|---:|---:|---:|---:|
| 3 m | 0.01874 | 0.00871 | 3.35777 |
| 5 m | 0.06804 | 0.03435 | 3.08872 |
| 8 m | 0.21169 | 0.09892 | 2.26771 |

At the second bend the car can still have positive heading while steering right to reduce it. In this scenario, a shorter chord decreases tracking error and increases peak steering demand. The 5 m run at 12 s ends at (59.72328, 3.498025) m with heading 0.0002971 rad. The maximum difference from the supplied CSV is below 10⁻¹⁴ across all compared channels.

## Notebook and assumptions

The web report places the original lane-change drawing beside the corrected sketch and indexes all eleven readable original scans. Page 8 needs the old heading of 0.032653 rad and the same 0.1 s timestep for the second Euler update. Page 11’s fixed-target example needs a radius near 28.68 m. Photos preserve the original drafts.

The model assumes a flat plane, ideal rolling, instantaneous steering, fixed wheelbase and constant speed. The simulation tracks an assigned path.
