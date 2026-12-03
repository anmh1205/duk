# Applications

The [DUK Workbench](../../applications/workbench/README.md) is the Qt interface
for the same scenarios, experiments and run bundles used by the
[headless CLI](../software/core.md#headless-experiments-and-metrics).

| Workspace | Use in verification |
| --- | --- |
| **Thí nghiệm** | Start with the benchmark template picker or open a JSON configuration. Move schedule rows up or down to set their order. Validate the fields, review the resolved JSON and compare it with the template. A failed validation marks the preview stale and lets you jump to the field from the workspace that requested validation. |
| **Chạy** | Queue batch runs or advance an interactive session by one control tick or to a target time. The plot identifies the displayed run and its parameter status. Save and inspect use that run once its bundle is available. A failed queue entry retains its diagnostic. Edits accepted while paused appear as pending, then show the effective time recorded in the trace. Interactive experiments use the baseline and first seed. |
| **So sánh** | Open one bundle or a directory of bundles. Overlay compatible traces on absolute time or align to the first matching event. Review metric deltas and spec differences. Jump uses the selected bundle's clock and works when a different bundle prevents the overlay. |
| **Kiểm chứng** | Run benchmark cases and refinement studies. Read each bundle's recorded acceptance bounds, verdicts and observed order. Click a convergence point to inspect the corresponding step run. Export Markdown, full-precision CSV, PNGs and reopenable case and refinement bundles. |
| **Mô hình** | Rebuild from the bundle's verified inputs and inspect a selected sample. The tree shows joints, body poses, frame Jacobians, contact quantities, loop residuals when available and mass-matrix conditioning. The skeleton uses the core's multibody forward kinematics. |

Trace plots draw sampled states as lines. Held commands apply forward from their
tick, interval means span the preceding interval, and events appear as markers.
Run and Model surface infeasible rigid contact from the recorded trace. Computed
tables and model values support selection and copying.

Reports include the resolved scenarios and metric settings, run IDs, parameter
status, and provenance. To reopen the report's runs, select its `bundles/`
directory in Compare or select an individual bundle in Compare or Model. A
trace channel selected in Verification can be included in the PNG export.

The [verification protocol](../research/verification-protocol.md) defines
the evidence expected at each level. The checked-in
[benchmark specs](../../research/benchmarks/README.md) use the
`synthetic_research_only` parameter set. The workbench displays the recorded
status alongside the run ID and keeps canonical field IDs in tooltips and data
exports.

[Application architecture placeholder](architecture.md).
