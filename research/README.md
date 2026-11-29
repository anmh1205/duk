# Research

`research/` reserves the following project areas:

| Directory | Scope |
| --- | --- |
| `experiments/` | Scientific experiments |
| `benchmarks/` | Comparable evaluation cases |
| `publications/` | Papers, theses and research materials |

The [DUK v3 synthetic parameters](experiments/duk-v3/README.md) support core
verification. Research documentation is reserved under
[Research](../docs/research/README.md) and [Experiments](../docs/experiments/README.md).

## Synthetic benchmarks

- [Free-flight conservation](benchmarks/dynamics/free_flight_conservation.json)
- [Reduced and cut-joint agreement](benchmarks/dynamics/formulation_agreement.json)
- [Rolling refinement](benchmarks/contact/rolling_refinement.json)
- [Drop and touchdown](benchmarks/contact/drop_touchdown.json)
- [LQR and whole-body lean recovery](benchmarks/balancing/lean_recovery_lqr_vs_wbc.json)
- [Whole-body priority](benchmarks/balancing/whole_body_priority.json)
- [Slip and sensor dropout](benchmarks/estimation/slip_and_dropout.json)

The [benchmark index](benchmarks/README.md) lists the questions and acceptance
metrics. The [verification protocol](../docs/research/verification-protocol.md)
maps them to the corresponding tests.

[Repository layout](../docs/architecture/repository-layout.md).
