# Core verification protocol

The Phase 2b evidence uses the declared
[synthetic research parameter set](../../research/experiments/duk-v3/synthetic.json).
The current checks establish behavior of the model, discretization,
controller and estimator on these inputs. Hardware validation remains open.

| Level | Observable evidence | Current evidence |
| --- | --- | --- |
| Equation verification | Compare analytical identities or derivatives at fixed configurations. | [Spatial maps](../../robot/software/core/tests/test_spatial.py), [multibody equations](../../robot/software/core/tests/test_multibody.py), [four-bar closure](../../robot/software/core/tests/test_fourbar.py), [disk Jacobians](../../robot/software/core/tests/test_wheel_contact.py), and [control task derivatives, static torques and QP constraints](../../robot/software/core/tests/test_phase2b_control.py). |
| Solution verification and convergence | Refine the integration step, compare against a finer solution, and check invariants and event times. | [Integration and event tests](../../robot/software/core/tests/test_integrators.py), [contact tests](../../robot/software/core/tests/test_contact_phase2a.py), and the [free-flight](../../research/benchmarks/dynamics/free_flight_conservation.json), [rolling refinement](../../research/benchmarks/contact/rolling_refinement.json) and [touchdown](../../research/benchmarks/contact/drop_touchdown.json) specs. |
| Cross-model and cross-engine agreement | Compare mapped state and dynamics under matched conventions. | [Planar oracle and tree tests](../../robot/software/core/tests/test_duk_tree.py), [reduced-view tests](../../robot/software/core/tests/test_reduced_views.py), [cut-joint trajectory test](../../robot/software/core/tests/test_cut_joint_dae.py), [formulation benchmark](../../research/benchmarks/dynamics/formulation_agreement.json) and [Pinocchio open-tree oracle](../../robot/software/core/tests/test_pinocchio_oracle.py). A full-robot cross-engine contact trajectory remains open. |
| Closed-loop and estimator benchmarks | Run a declared perturbation or fault with explicit observations and acceptance bounds. | [Compliant lean recovery](../../research/benchmarks/balancing/lean_recovery_lqr_vs_wbc.json) uses labelled truth feedback. [Whole-body priority](../../research/benchmarks/balancing/whole_body_priority.json) checks the locked task output. [Slip and dropout](../../research/benchmarks/estimation/slip_and_dropout.json) exercises the sensor path. [Estimator tests](../../robot/software/core/tests/test_phase2b_estimation.py) exercise the covariance and bias estimates separately. |

Each refinement study preserves the control clock and compares to its
finest declared step. Observed order uses adjacent error ratios, so it
depends on the selected step sizes, contact transients and reference error.
Read the per-step errors alongside the order. The drop benchmark uses the
first bracketed touchdown and records subsequent compliant penetration.

For each comparison retain the resolved scenario, parameter and geometry
hashes, git revision and dirty flag where available, package versions,
platform, seed and trace. The runner stores those inputs and results in a
[run bundle](../software/core.md#headless-experiments-and-metrics).
The [benchmark index](../../research/benchmarks/README.md) records the
research question and acceptance measures for each spec.
