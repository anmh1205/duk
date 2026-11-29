# Applications

The [DUK Workbench](../../applications/workbench/README.md) is the Qt interface
for the same scenarios, experiments and run bundles used by the
[headless CLI](../software/core.md#headless-experiments-and-metrics).

| Workspace | Use in verification |
| --- | --- |
| **Thí nghiệm** | Open a benchmark template or build a scenario or experiment using the core schema. Validate the fields, review the resolved JSON and compare it with the template before running. |
| **Chạy** | Queue batch runs or step through a scenario at control ticks. Inspect live traces and the event timeline, edit the schedule while paused, and save a run bundle under `data/results/`. Applied user edits record requested and effective times. Interactive experiments use the baseline and first seed. |
| **So sánh** | Load multiple run bundles, overlay compatible channels on a common clock or align them to their first matching event, and review metric deltas and spec differences. These comparisons support cross-model checks and perturbation or fault studies. |
| **Kiểm chứng** | Run benchmark cases and refinement studies, check spec-defined acceptance limits, and inspect observed order and the underlying refinement samples. Export Markdown, CSV and PNG evidence with run identifiers and provenance. |
| **Mô hình** | Inspect sample-level joint state, torques, body poses, frame Jacobians, contact quantities, loop residuals when available, and mass-matrix conditioning. The skeleton uses the core's multibody forward kinematics. |

The [verification protocol](../research/verification-protocol.md) defines the
evidence expected at each level. The checked-in [benchmark specs](../../research/benchmarks/README.md)
use the synthetic parameter set. The workbench's offscreen tests cover the form,
interactive runs, cancellation and window shutdown, comparisons, convergence
and model inspection.

[Application architecture placeholder](architecture.md).
