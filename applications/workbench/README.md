# DUK Workbench

The Qt workbench edits versioned scenarios, runs and compares bundles, and
inspects evidence from the core verification protocol.

From the repository root:

```bash
python -m pip install -e './robot/software/core[research,test]' -e ./applications/workbench
python -m duk_workbench
QT_QPA_PLATFORM=offscreen python -m pytest -q applications/workbench/tests
```

Choose a benchmark template from the picker on the opening **Thí nghiệm**
page. Run and Verification point back to the editor when you start without a
configuration. Validation errors can jump to the affected field.

Run identifies the trace on screen and enables Save and Inspect when that
run has a completed bundle. Verification exports the recorded bounds and
verdicts, resolved scenarios, parameter status and links to portable case and
refinement bundles in the report directory. Open those directories in Compare
or Model.

The [application guide](../../docs/applications/README.md) describes the five
workspaces. Headless execution uses the
[core experiment CLI](../../docs/software/core.md#headless-experiments-and-metrics).
