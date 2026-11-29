# Synthetic research benchmarks

All specs use the versioned synthetic parameter set. Scenario settings and
acceptance thresholds apply to the particular run described here.

| Benchmark | Research question | Acceptance metric |
| --- | --- | --- |
| [Free-flight conservation](dynamics/free_flight_conservation.json) | How much mechanical energy drifts over 30 ms of unactuated free flight? | Maximum absolute drift ≤ 1 μJ. |
| [Formulation agreement](dynamics/formulation_agreement.json) | Do the reduced and cut-joint models yield the same lifted states in free flight? | Pose difference ≤ 1e-7 and tangent difference ≤ 1e-6 in mixed SI norms, with maximum cut-joint closure residual ≤ 1e-8 m. |
| [Rolling refinement](contact/rolling_refinement.json) | How do rolling errors vary with integration step and slip scale? | Observed pose error order ≥ 2 for the declared steps and peak slip ≤ 0.03 m/s on the finest run, at each slip scale. |
| [Drop and touchdown](contact/drop_touchdown.json) | When does a 50 mm drop first touch down, and how deep does the tire penetrate? | Touchdown between 0.100 and 0.102 s and peak penetration ≤ 7 mm. |
| [Lean recovery](balancing/lean_recovery_lqr_vs_wbc.json) | How quickly do LQR and weighted WBC recover from a 0.10 rad lean with explicit truth observations? | Settle inside 2° by 0.85 s, finish inside 2°, and record zero QP failures. |
| [Whole-body priority](balancing/whole_body_priority.json) | Can a conflicting secondary pitch task change the primary pitch acceleration? | Maximum attained-output change ≤ 1e-5 rad/s² and zero QP failures. |
| [Slip and dropout](estimation/slip_and_dropout.json) | Can rolling odometry reject encoder-injected or drive-induced slip and retain low velocity error through sensor loss? | Velocity RMSE ≤ 0.03 m/s, at least four rejected slip ticks and at least four dropout ticks per run. |

The [core guide](../../docs/software/core.md#headless-experiments-and-metrics)
describes the CLI and bundle format. The [verification protocol](../../docs/research/verification-protocol.md)
maps the cases to the corresponding verification levels.
