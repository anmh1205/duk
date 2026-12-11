# Synthetic research benchmarks

All specs use the versioned synthetic parameter set. Scenario settings and
acceptance thresholds apply to the particular run described here.

| Benchmark | Research question | Acceptance metric |
| --- | --- | --- |
| [Free-flight conservation](dynamics/free_flight_conservation.json) | How much mechanical energy drifts over 30 ms of unactuated free flight? | Maximum absolute drift ≤ 1 μJ. |
| [Formulation agreement](dynamics/formulation_agreement.json) | Do the reduced and cut-joint models yield the same lifted states in free flight? | Pose difference ≤ 1e-7 and tangent difference ≤ 1e-6 in mixed SI norms, with maximum cut-joint closure residual ≤ 1e-8 m. |
| [Rolling refinement](contact/rolling_refinement.json) | How do rolling errors vary with integration step and slip scale? | At every slip scale, observed pose order ≥ 2 from a consistent fine range, reference peak slip ≤ 0.03 m/s, and damped-mode amplification ≤ 1 at every step. Maximum trajectory pose and rate errors ≤ 1e-6 and 0.01 in mixed SI norms, and maximum peak-slip error ≤ 0.0001 m/s. |
| [Drop and touchdown](contact/drop_touchdown.json) | When does a 50 mm drop first touch down, and how deep does the tire penetrate? | Touchdown between 0.100 and 0.102 s and peak penetration ≤ 7 mm. |
| [Lean recovery](balancing/lean_recovery_lqr_vs_wbc.json) | How quickly do LQR and weighted WBC recover from a 0.10 rad lean with explicit truth observations? | Settle inside 2° by 0.85 s, finish inside 2°, and record zero QP failures. |
| [Closed-loop EKF B1](balancing/B1.md) | Does the same floating-base LQR recover with estimated state, including unilateral friction loss and temporary encoder loss? | Full 0.9 s, settle within ±2° by 0.85 s, verify four missing-state commands in the fault arm. |
| [Closed-loop EKF B2](balancing/B2.md) | Does the same robot model recover with friction loss alone, encoder loss alone, or both? | Four paired EKF arms per seed, unchanged full-horizon ±2° gate, pre-event state/command checks. |
| [Whole-body priority](balancing/whole_body_priority.json) | Can a conflicting secondary pitch task change the primary pitch acceleration? | Maximum attained-output change ≤ 1e-5 rad/s² and zero QP failures. |
| [Slip and dropout](estimation/slip_and_dropout.json) | Can rolling odometry reject slip, retain low velocity error through sensor loss and report consistent uncertainty? | Velocity RMSE ≤ 0.03 m/s, at least four rejected slip ticks and at least four dropout ticks per run. The drive-slip variant also requires rejection within 10 ms of the effective drive change, zero rolling updates on measured contacts slipping above 0.009 m/s, and 12-state NEES averaged over three independent runs at 0.15 s in the central 95% interval `[7.11196, 18.14576]`. |

For B2, use a clean checkout with `--expected-commit` for revision-pinned
evidence. Omitting the pin permits exploratory dirty runs and is not proof
of source identity. The B2 scorer checks the reported encoder position/rate
against the recorded plant and seeded synthetic noise at every available
decision, advancing the noise stream even while the packet is masked. This
is a consistency check, not authentication or validation of real sensors.

The rolling refinement sweep retains the 24 ms horizon and uses four
step sizes from 0.25 ms to 0.03125 ms. The former 0.5 ms step amplifies a
damped mode by about 16.9 at the 0.01 m/s slip scale and would fail the
local stability bound.

The [core guide](../../docs/software/core.md#headless-experiments-and-metrics)
describes the CLI and bundle format. The [verification protocol](../../docs/research/verification-protocol.md)
maps the cases to the corresponding verification levels.
