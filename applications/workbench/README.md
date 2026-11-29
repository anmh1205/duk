# DUK Workbench

The Qt workbench edits versioned scenarios, runs and compares bundles, and
inspects evidence from the core verification protocol.

From the repository root:

```bash
python -m pip install -e './robot/software/core[research,test]' -e ./applications/workbench
python -m duk_workbench
QT_QPA_PLATFORM=offscreen python -m pytest -q applications/workbench/tests
```

The [application guide](../../docs/applications/README.md) describes the five
workspaces. Headless execution uses the
[core experiment CLI](../../docs/software/core.md#headless-experiments-and-metrics).
