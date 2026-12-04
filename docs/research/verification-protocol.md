# Core verification protocol

The Phase 2b evidence uses the declared
[synthetic research parameter set](../../research/experiments/duk-v3/synthetic.json).
The current checks establish behavior of the model, discretization,
controller and estimator on these inputs. Hardware validation remains open.

| Level | Observable evidence | Current evidence |
| --- | --- | --- |
| Equation verification | Compare analytical identities or derivatives at fixed configurations. | [Spatial maps](../../robot/software/core/tests/test_spatial.py), [multibody equations](../../robot/software/core/tests/test_multibody.py), [four-bar closure](../../robot/software/core/tests/test_fourbar.py), [disk Jacobians](../../robot/software/core/tests/test_wheel_contact.py), and [control task derivatives, static torques and QP constraints](../../robot/software/core/tests/test_phase2b_control.py). |
| Solution verification and convergence | Refine the integration step, compare against a finer solution, and check invariants and event times. | [Integration and event tests](../../robot/software/core/tests/test_integrators.py), [contact tests](../../robot/software/core/tests/test_contact_phase2a.py), and the [free-flight](../../research/benchmarks/dynamics/free_flight_conservation.json), [rolling refinement](../../research/benchmarks/contact/rolling_refinement.json) and [touchdown](../../research/benchmarks/contact/drop_touchdown.json) specs. The [audit regressions](../../robot/software/core/tests/test_core_audit_regressions.py) run the exact checked-in touchdown and rolling cases against their declared bounds. The rolling sweep is marked `slow`. |
| Cross-model and cross-engine agreement | Compare mapped state and dynamics under matched conventions. | [Planar oracle and tree tests](../../robot/software/core/tests/test_duk_tree.py), [reduced-view tests](../../robot/software/core/tests/test_reduced_views.py), [cut-joint trajectory test](../../robot/software/core/tests/test_cut_joint_dae.py), [formulation benchmark](../../research/benchmarks/dynamics/formulation_agreement.json) and [Pinocchio open-tree oracle](../../robot/software/core/tests/test_pinocchio_oracle.py). A full-robot cross-engine contact trajectory remains open. |
| Closed-loop and estimator benchmarks | Run a declared perturbation or fault with explicit observations and acceptance bounds. | [Compliant lean recovery](../../research/benchmarks/balancing/lean_recovery_lqr_vs_wbc.json) uses labelled truth feedback. [Whole-body priority](../../research/benchmarks/balancing/whole_body_priority.json) checks the locked task output. [Slip and dropout](../../research/benchmarks/estimation/slip_and_dropout.json) checks drive-slip rejection within 10 ms, zero rolling updates on slipping wheels and two-sided ensemble NEES. [Estimator tests](../../robot/software/core/tests/test_phase2b_estimation.py) exercise static consistency and bias estimates. |

Each refinement study preserves the control clock and compares to its
finest declared step. The rolling sweep bounds the maximum errors across
all steps and checks the local RK4 gain of damped modes about the preloaded
initial state. An order requires two consecutive positive adjacent ratios
within 0.5 order units. The drop benchmark uses the first bracketed touchdown
and records subsequent compliant penetration. An infeasible rigid step
invalidates the case and its metrics.

Drive-slip consistency uses one posterior per run at 0.15 s, the last
control tick after the scheduled dropouts. The static no-slip test uses
one posterior per run at 0.24 s. Each check averages across the three
independent seeds (63, 64 and 24), with separate streams for the prior, IMU
and encoders. Under the Gaussian consistency hypothesis, the sum of the
three 12-state NEES values follows a chi-square distribution with 36
degrees of freedom. Dividing the central 95% quantiles by three gives
`[7.11196, 18.14576]` for the average. A result below the interval indicates
underconfidence and a result above it indicates overconfidence for that
check. Per-run time means and peaks are descriptive because the time
samples share a trajectory and are correlated.

NEES uses right attitude error, world velocity and both IMU bias vectors.
The 12-state covariance contains no position. The synthetic prior draws
include yaw with a known distribution relative to the initial world
frame, so the full-state check includes that prior uncertainty. Absolute
heading observability remains outside this check. The test measures
calibration at the specified checkpoints and synthetic initial conditions.

For each comparison retain the resolved scenario, parameter and geometry
files and hashes, loaded parameter status, metric settings, acceptance
bounds and verdicts, git revision and dirty flag where available, package
versions, platform, seed and trace. The runner stores those inputs and results in a
[run bundle](../software/core.md#headless-experiments-and-metrics).
The [benchmark index](../../research/benchmarks/README.md) records the
research question and acceptance measures for each spec.
