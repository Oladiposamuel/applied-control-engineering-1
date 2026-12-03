# Vehicle longitudinal control

This study integrates a nonlinear forward-motion plant, three algebraic controller modes and traction limits with explicit Forward Euler. The goal is to explain grade disturbance, steady speed error and the difference between force capacity and delivery. [Handwritten evidence and corrections](docs/handwritten/README.md) · [Signal flow](docs/architecture.md) · [Verification](docs/verification.md)

## Grade change at 10 seconds

The E06 and E07 vehicles enter the 10° grade at the same 25 m/s. Both use the same traction and power limits.

| Controller | Requested traction at 10 s | Net acceleration at 10 s | Speed at 60 s |
|---|---:|---:|---:|
| Fixed feedforward + P | 1,755.04 N | −0.847 m/s² | 22.554 m/s |
| Grade-aware feedforward + P | 3,025.26 N | 0.000 m/s² | 25.000 m/s |

At the event, speed error is zero and fixed feedforward leaves about 1,270 N of resistance uncompensated. As the vehicle slows, the proportional term rises until delivered force balances resistance at the lower speed. Grade-aware feedforward supplies the additional force immediately under exact grade observation and an exact load model.

![Incline free-body schematic with separate weight decomposition](docs/free-body.svg)

## Force balance and state

Use distance along the road and forward velocity as the states. With positive uphill grade, the normal reaction is $N=mg\cos\theta$. Rolling, quadratic drag and the uphill weight component sum to $R(v,\theta)=C_{rr}N+\tfrac12\rho C_d A_f v^2+mg\sin\theta$. Weight components are projections of one gravity vector. The default values are 1500 kg, 9.81 m/s², rolling coefficient 0.015, air density 1.225 kg/m³, drag coefficient 0.30 and frontal area 2.2 m². Use radians in trigonometry.

$$
\dot{[x,v]}=\left[v,\frac{u_{actual}-R(v,\theta)}{m}\right].
$$

At 5°, 20 m/s and 4000 N, rolling load is 219.885 N, drag is 161.700 N, grade load is 1282.497 N, and acceleration is +1.557279 m/s². Doubling speed quadruples drag from 161.7 to 646.8 N. On a fixed grade, acceleration is independent of position.

## Equilibrium and grade step

With constant force and positive drag coefficient $k=\tfrac12\rho C_dA_f$, the nonnegative speed root is $v_{eq}=\sqrt{(u-C_{rr}mg\cos\theta-mg\sin\theta)/k}$ when traction covers the static terms. Position continues to increase at constant speed. Ideal 4000 N traction gives 78.602798 m/s at 5° and 55.101983 m/s at 10°. These are mathematical benchmarks. A right-continuous grade change updates the force balance at the event sample. The old equilibrium speed persists instantaneously, so the drag remains continuous and acceleration becomes −0.846815 m/s².

## Explicit Euler

Evaluate every signal at the old state and the current grade. Then use $x_{k+1}=x_k+\Delta t\,v_k$ and $v_{k+1}=\max(0,v_k+\Delta t\,a_k)$. From 100 m and 25 m/s, with 2000 N, 5° and one-second steps:

| Time (s) | Position (m) | Speed (m/s) | Raw acceleration (m/s²) |
|---:|---:|---:|---:|
| 0 | 100.000000 | 25.000000 | 0.163308 |
| 1 | 125.000000 | 25.163308 | 0.161100 |
| 2 | 150.163308 | 25.324408 | 0.158908 |
| 3 | 175.487716 | 25.483316 | 0.156732 |
| 4 | 200.971032 | 25.640049 | 0.154573 |

The terminal row evaluates forces and has blank outgoing-step diagnostics. At zero, the numerical clamp prevents reversal. During a step that crosses zero, the old-speed position update can overestimate stopping distance.

[Handwritten Euler steps (page 06)](docs/handwritten/originals/06_forward_euler.jpeg) show the old-speed position update used in the table.

## Feedforward, feedback and actuator

Open loop commands constant traction. Fixed feedforward adds $R(v_{ref},\theta_{nominal})$ to $K_p(v_{ref}-v)$; grade-aware feedforward uses measured grade. At 22 m/s with reference 25 m/s and gain 500 N·s/m, the nominal bias is 1755.038 N and P contributes 1500 N. The plant uses drag at the actual speed, yielding +1.038000 m/s². When grade changes, fixed feedforward initially remains 1755.038 N and produces −0.846815 m/s² at zero speed error. Grade-aware feedforward immediately requests 3025.261 N and balances the modeled load. Feedback corrects mismatches between the predicted and actual response.

At or below base speed $P_{max}/F_{max}=25$ m/s, the default capacity is 4000 N. Above base speed it is $100000/v$ N. Clamp the command to zero and, when limits are active, to the current capacity. Wheel power is delivered traction times speed. At 40 m/s a 1000 N request delivers 1000 N, and a 4000 N request delivers 2500 N. At 5° this gives +0.233879 m/s² instead of the ideal comparator’s +1.233879 m/s². At 25 m/s and 5°, 1755.038 N can balance resistance even though capacity is 4000 N.

![E06 and E07 speed, error, delivered force and grade with a 10 s event. Both are constrained, dt 0.1 s.](results/feedforward_comparison.png)

![E08 constrained and E09 ideal, dt 0.1 s.](results/power_comparison.png)

[Power limits (page 11)](docs/handwritten/originals/11_power_constraints.jpeg) and the [integrated model draft (page 12)](docs/handwritten/originals/12_integrated_model_draft.jpeg) explain the actuator correction. Capacity sets the upper bound on the controller request.

## Reproducible experiments and scope

See the [results directory](results/) for scenario CSV, metadata, PNG/SVG plots and [four GIFs](results/animations/). Early exercises use the ideal upper-limit setting. Parameters are educational. The plant assumes still air, fixed mass, nonnegative prescribed grade, exact instantaneous grade observation and no slip. Wheel power is mechanical. Braking, battery, lateral dynamics, real-vehicle validation, advanced solvers and MPC are outside this project. Lateral dynamics is a separate next topic.

The fixed-feedforward vehicle finished at **22.553611 m/s**, or **2.446389 m/s** below target. With the same grade schedule and limits, the grade-aware run held **25 m/s**. The constrained and ideal 40 m/s cases finished at **43.747779 m/s** and **74.692600 m/s** respectively. The [verification record](docs/verification.md) includes all nine results.

## Handwritten figures

The [captioned appendix](docs/handwritten/README.md) records the status of all twelve pages. These selected originals trace the verified steps:

![Initial uphill force balance. The corrected schematic uses road-aligned gravity components.](docs/handwritten/originals/01_hill_forces.jpeg)

![Acceleration is about −0.85 m/s². Drag is unchanged at the instant of the step. Rounded equilibrium speed explains the small difference.](docs/handwritten/originals/03_grade_step_corrected.jpeg)

![At x = 100 m, v = 25 m/s and u = 2000 N, acceleration is about 0.1633 m/s². Position does not enter the force balance on a fixed grade.](docs/handwritten/originals/05_state_evaluation.jpeg)

![Position uses the old speed. The Euler table above reports all five samples.](docs/handwritten/originals/06_forward_euler.jpeg)

![Fixed feedforward and zero initial speed error yield −0.8468 m/s² just after the grade change.](docs/handwritten/originals/08_fixed_feedforward_disturbance.jpeg)

![Grade-aware feedforward evaluates rolling, drag and grade at the reference speed and observed grade.](docs/handwritten/originals/09_grade_aware_derivation.jpeg)

![At 40 m/s the constrained acceleration is about 0.234 m/s². Capacity at 10 m/s is 4000 N, and capacity at zero uses the force branch.](docs/handwritten/originals/11_power_constraints.jpeg)
