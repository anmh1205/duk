import csv
import json
import os
from dataclasses import replace
from pathlib import Path
from threading import Event
from time import monotonic, sleep

import numpy as np
import pytest

from duk_core.experiments.runner import (
    build_plant,
    prepare_session,
    run_experiment,
    run_scenario,
)
from duk_core.experiments.schema import ExperimentSpec, ScenarioSpec, load_spec, thaw
from duk_core.metrics.registry import benchmark_registry
from duk_core.multibody.algorithms import (
    forward_kinematics,
    frame_jacobian,
    frame_placement,
)
from duk_core.simulation.trace import Trace

pytestmark = pytest.mark.workbench
ROOT = Path(__file__).resolve().parents[3]
BENCHMARKS = ROOT / "research" / "benchmarks"
FREE_FLIGHT = BENCHMARKS / "dynamics" / "free_flight_conservation.json"


@pytest.fixture(scope="session")
def qt_app():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("PySide6")
    widgets = pytest.importorskip("PySide6.QtWidgets")
    pytest.importorskip("pyqtgraph")
    return widgets.QApplication.instance() or widgets.QApplication([])


@pytest.fixture
def window(qt_app):
    from duk_workbench.window import MainWindow

    window = MainWindow(ROOT)
    yield window
    window.close()
    qt_app.processEvents()


@pytest.fixture
def wait(qt_app):
    def until(predicate):
        deadline = monotonic() + 5
        while not predicate() and monotonic() < deadline:
            qt_app.processEvents()
            sleep(0.002)
        assert predicate(), "The expected workbench state was not reached"
        qt_app.processEvents()

    return until


@pytest.fixture(scope="module")
def free_flight():
    return load_spec(FREE_FLIGHT)


@pytest.fixture(scope="module")
def free_bundle(free_flight):
    return run_scenario(free_flight.baseline)


def test_schema_form_round_trips_scenarios_and_experiments(qt_app):
    from duk_workbench.scenario import SchemaForm

    form = SchemaForm()
    for path in sorted(BENCHMARKS.glob("*/*.json")):
        spec = load_spec(path)
        experiment = thaw(spec.data)
        form.set_data(experiment, "experiment")
        assert form.data() == experiment, path
        rebuilt = ExperimentSpec.from_dict(form.data(), base_dir=path.parent)
        assert list(rebuilt.cases()) == list(spec.cases())

        scenario = spec.baseline.to_dict()
        form.set_data(scenario, "scenario")
        assert ScenarioSpec.from_dict(form.data()) == spec.baseline


def test_editor_routes_core_errors_to_field_and_schedule_cell(window, wait, tmp_path):
    from duk_workbench.i18n import tr

    editor, form = window.editor, window.editor.form
    editor.open_path(FREE_FLIGHT, template=True)
    wait(lambda: editor.status.text() == tr("valid"))
    path = "experiment.baseline.initial_state.hip_angle"
    node = form.nodes[path]
    node.editor.setText('"bad angle"')
    editor.validate()
    wait(lambda: form.tree.currentItem() is node.item)
    assert node.item.text(2) == tr("expected_real")
    assert node.item.toolTip(2).startswith(path)

    node.editor.setText("1,6580627893946132")
    form.schedule.add(
        {"time": -0.001, "field": "plant.friction", "value": [0.65, 0.65]}
    )
    editor.validate()
    wait(
        lambda: form.schedule.toolTip().startswith(
            "experiment.baseline.schedule[0].time"
        )
    )
    assert form.schedule.table.currentRow() == 0
    assert form.schedule.table.currentColumn() == list(form.schedule.fields).index(
        "time"
    )
    assert not node.item.text(2)

    form.schedule.remove()
    editor.validate()
    wait(lambda: editor.status.text() == tr("valid"))
    assert form.schedule.toolTip() == ""
    assert (
        json.loads(editor.preview.toPlainText())["baseline"]["initial_state"][
            "hip_angle"
        ]
        == 1.6580627893946132
    )
    assert '+    "schedule": []' in editor.difference.toPlainText()

    # Reject duplicate keys using the same reader as the headless CLI.
    path = tmp_path / "invalid.json"
    path.write_text('{"duration": 1, "duration": 2}', encoding="utf-8")
    editor.open_path(path)
    wait(lambda: editor.status.text() == tr("duplicate_json"))


def test_interactive_run_matches_batch_with_schedule_edit(window, wait, free_flight):
    data = thaw(free_flight.data)
    baseline = data["baseline"] = free_flight.baseline.to_dict()
    period = baseline["control_period"] = baseline["control_period"] / 2
    window.editor.form.set_data(data, "experiment")
    view = window.run
    view.enqueue(True)
    wait(view.schedule.isEnabled)

    for _ in range(5):
        view.command("step")
    wait(lambda: view.trace.time[-1] == 0.0125)
    assert view.schedule.time.text() == "0,0125"
    view.command("pause")
    wait(view.schedule.isEnabled)
    edit = {
        "time": 5.5 * period,
        "field": "controller.torque",
        "value": [0, 0, 0.1, -0.1],
    }
    view.schedule.time.setText(str(edit["time"]).replace(".", ","))
    view.schedule.field.setCurrentIndex(view.schedule.field.findData(edit["field"]))
    view.schedule.value.setText(json.dumps(edit["value"]))
    view.schedule.apply()
    view.command("resume")
    wait(lambda: view.worker is None and len(view.bundles) == 1)

    interactive = next(iter(view.bundles.values()))
    baseline["schedule"] = [edit]
    experiment = ExperimentSpec.from_dict(data)
    (batch,) = run_experiment(experiment, registry=benchmark_registry())
    assert interactive.metrics == batch.bundle.metrics
    assert interactive.terminal_reason == "t_final"
    (event,) = interactive.events
    assert event["source"] == "user"
    assert event["requested_time"] == edit["time"]
    assert event["effective_time"] == 0.015
    trace = interactive.trace.to_dict()
    trace["channels"]["schedule"]["values"][6][0].pop("source")
    assert trace == batch.bundle.trace.to_dict()


@pytest.mark.parametrize("close_window", [False, True])
def test_cancels_during_a_tick_and_shuts_down_workers(
    window, wait, free_flight, monkeypatch, close_window
):
    from PySide6.QtCore import Qt
    from shiboken6 import isValid

    from duk_workbench import run_view

    entered, release, terminated = Event(), Event(), Event()
    integrated = []
    data = free_flight.baseline.to_dict()
    data["duration"] = 100
    window.editor.form.set_data(data, "scenario")

    def prepare(spec, cancelled, *, registry, **options):
        factory = registry.integrators["rk4"]

        class BlockingIntegrator:
            def __init__(self, **kwargs):
                self.integrator = factory(**kwargs)
                self.adaptive = self.integrator.adaptive

            def step(self, *args):
                integrated.append(args[1])
                entered.set()
                if not release.wait(5):
                    raise RuntimeError("Test did not release the in-flight integration")
                return self.integrator.step(*args)

        registry.integrators["rk4"] = BlockingIntegrator
        return prepare_session(spec, cancelled, registry=registry, **options)

    monkeypatch.setattr(run_view, "prepare_session", prepare)
    view = window.run
    view.enqueue(True)
    wait(view.schedule.isEnabled)
    worker = view.worker
    worker.finished.connect(terminated.set, Qt.ConnectionType.DirectConnection)
    cancel = worker.cancel

    def cancel_and_release():
        cancel()
        release.set()

    monkeypatch.setattr(worker, "cancel", cancel_and_release)
    view.command("resume")
    wait(entered.is_set)

    try:
        if close_window:
            window.close()
            wait(terminated.is_set)
            assert not isValid(worker) or not worker.isRunning()
            wait(lambda: not window.hub.active)
        else:
            view.cancel()
            wait(lambda: view.worker is None and len(view.bundles) == 1)
            bundle = next(iter(view.bundles.values()))
            assert bundle.terminal_reason == "cancelled"
            np.testing.assert_array_equal(
                bundle.trace.time, [0.0, data["control_period"]]
            )
        assert integrated == [0.0]
    finally:
        release.set()


def test_compare_rejects_incompatible_units_and_plots_event_offsets(
    window, free_bundle
):
    from duk_workbench.i18n import tr

    def with_event(time, unit="J"):
        data = free_bundle.trace.to_dict()
        data["channels"]["energy"]["unit"] = unit
        data["channels"]["events"]["values"][2] = [{"name": "touchdown", "time": time}]
        return replace(free_bundle, trace=Trace.from_dict(data))

    first, second = with_event(0.006), with_event(0.014)
    view = window.compare
    view.add({"a": first, "bad": with_event(0.014, "W")})
    view.channels.setCurrentIndex(view.channels.findData("energy"))
    assert view.status.text() == tr("incompatible", run="bad", channel=tr("energy"))
    assert not view.plot.listDataItems()

    view.remove()
    view.add({"b": second})
    view.alignment.setCurrentIndex(view.alignment.findData("touchdown"))
    plots = view.plot.listDataItems()
    assert len(plots) == 2
    np.testing.assert_allclose(
        plots[0].xData, first.trace.time - 0.006, rtol=0, atol=1e-12
    )
    np.testing.assert_allclose(
        plots[1].xData, second.trace.time - 0.014, rtol=0, atol=1e-12
    )
    opened = []
    view.open_sample = lambda bundle, index, run_id: opened.append(
        (bundle, index, run_id)
    )
    view.time.setText("0,001")
    view.jump()
    assert opened == [(second, 3, "b")]


def test_verification_matches_core_order_and_opens_refinement(
    window, wait, free_flight, tmp_path
):
    from duk_workbench.i18n import number, tr
    from duk_workbench.report import export_report

    data = thaw(free_flight.data)
    data["baseline"] = free_flight.baseline.to_dict()
    data["baseline"]["integrator"]["name"] = "euler"
    data["refinement_steps"] = [0.005, 0.0025, 0.00125]
    window.editor.form.set_data(data, "experiment")
    view = window.verification
    view.run(True)
    wait(lambda: bool(view.evidence))
    (record,) = view.evidence.values()
    view.quantities.setCurrentIndex(view.quantities.findData("pose"))
    order = record.bundle.metrics["pose_order"]
    assert order is None and number(order) in view.order.text()
    assert view.acceptance.rowCount() == 1
    assert view.acceptance.item(0, 0).text() == tr("energy_drift")
    assert view.acceptance.item(0, 0).toolTip() == "energy_drift"

    opened = []
    view.open_sample = lambda bundle, index, run_id: opened.append(
        (bundle, index, run_id)
    )
    (item,) = view.plot.listDataItems()
    point = item.scatter.points()[0]
    item.sigPointsClicked.emit(item, [point], None)
    step = float(point.data())
    underlying = record.refinements[step]
    assert opened == [
        (underlying, len(underlying.trace.time) - 1, record.step_id(step))
    ]

    report = tmp_path / "evidence"
    export_report(report, [record], Event())
    with (report / "convergence.csv").open(newline="", encoding="utf-8") as stream:
        rows = [row for row in csv.DictReader(stream) if row["quantity"] == "pose"]
    assert [(float(row["step_s"]), float(row["error"])) for row in rows] == list(
        record.bundle.metrics["pose_errors"]
    )
    assert all(row["observed_order"] == "" for row in rows)
    assert (report / f"{record.run_id}--pose.png").read_bytes().startswith(b"\x89PNG")
    text = (report / "report.md").read_text(encoding="utf-8")
    assert record.step_id(step) in text
    assert record.bundle.provenance["geometry_sha256"] in text


def test_benchmark_report_contains_acceptance_and_a_trace_figure(
    qt_app, free_flight, tmp_path
):
    from duk_workbench.report import export_report
    from duk_workbench.verification import run_study

    cancellation = Event()
    (record,) = run_study(free_flight, "free-flight", None, cancellation)
    report = tmp_path / "benchmark"
    export_report(report, [record], cancellation)
    with (report / "acceptance.csv").open(newline="", encoding="utf-8") as stream:
        (row,) = csv.DictReader(stream)
    assert row["run_id"] == record.run_id
    assert float(row["max"]) == free_flight.data["acceptance"]["energy_drift"]["max"]
    assert float(row["value"]) == record.bundle.metrics["energy_drift"]
    assert row["pass"] == "True"
    assert (report / f"{record.run_id}--energy.png").read_bytes().startswith(b"\x89PNG")


@pytest.mark.parametrize("formulation", ["reduced", "cut_joint"])
def test_model_view_matches_direct_core_at_selected_sample(
    window, wait, free_flight, formulation, monkeypatch
):
    data = free_flight.baseline.to_dict()
    data["formulation"] = formulation
    data["duration"] = 0.01
    data["controller"]["settings"]["torque"] = [0.021, 0.043, 0.065, -0.087]
    spec = ScenarioSpec.from_dict(data)
    bundle = run_scenario(spec)
    view = window.model
    captured = []
    render = view.render

    def capture(details, index):
        captured.append((details, index))
        render(details, index)

    monkeypatch.setattr(view, "render", capture)
    view.open(bundle, 0)
    wait(lambda: len(captured) == 1)
    view.sample.setValue(1)
    wait(lambda: len(captured) == 2)
    details, index = captured[-1]
    assert index == 1

    plant = build_plant(spec)
    model = plant.duk.model
    trace = bundle.trace
    q, v, tau = (trace.channels[key].values[index] for key in ("q", "v", "tau"))
    full_q, full_v = plant.to_full(q, v)
    fk = forward_kinematics(model, full_q, full_v)
    terms = plant.terms(q, v)
    output = plant.acceleration(trace.time[index], q, v, tau)
    assert details.mass_condition == pytest.approx(np.linalg.cond(terms.mass))
    for body, pose in zip(model.bodies, fk.world_transforms, strict=True):
        result = details.bodies[body.name]
        np.testing.assert_array_equal(result["q"], full_q[body.q_slice])
        np.testing.assert_array_equal(result["v"], full_v[body.v_slice])
        np.testing.assert_array_equal(result["τ"], (plant.duk.S @ tau)[body.v_slice])
        np.testing.assert_array_equal(result["pose"][0], pose.p)
        np.testing.assert_array_equal(result["pose"][1], pose.R)
    for name, result in details.frames.items():
        jacobian = frame_jacobian(model, fk, name, "local_world_aligned")
        assert result["rank"] == np.linalg.matrix_rank(jacobian)
        assert result["condition"] == pytest.approx(np.linalg.cond(jacobian))
        np.testing.assert_array_equal(
            result["pose"][0], frame_placement(model, fk, name).p
        )
    for side, wheel in enumerate(plant.duk.wheels):
        contact = details.contacts[model.bodies[wheel.body].name]
        assert contact["gap"] == pytest.approx(output.gaps[side])
        np.testing.assert_array_equal(contact["slip"], output.slip_velocities[side])
        np.testing.assert_array_equal(
            contact["plant_force"], output.contact_forces[side]
        )
        assert contact["predicted_force"] is None
    if formulation == "cut_joint":
        np.testing.assert_array_equal(details.loop, output.loop_residual)
    else:
        assert details.loop is None
    (first_child,) = [i for i, body in enumerate(model.bodies) if body.name == "AB_L"]
    np.testing.assert_array_equal(details.segments[0, 0], fk.world_transforms[0].p)
    np.testing.assert_array_equal(
        details.segments[0, 1], fk.world_transforms[first_child].p
    )
    assert all(plot.listDataItems() for plot in view.skeleton.projections)


def test_model_view_distinguishes_plant_and_controller_contact_forces(window, wait):
    from PySide6.QtCore import Qt

    from duk_workbench.i18n import display, tr

    pytest.importorskip("osqp")
    spec = load_spec(BENCHMARKS / "balancing" / "whole_body_priority.json").baseline
    data = spec.to_dict()
    data["duration"] = data["control_period"]
    bundle = run_scenario(ScenarioSpec.from_dict(data))
    predicted = bundle.trace.channels["control"].values[0]["contact_forces"]
    assert predicted is not None

    view = window.model
    view.open(bundle, 0)
    wait(view.sample.isEnabled)
    model = view.plant.duk.model
    tree_nodes = view.tree.findItems(
        "", Qt.MatchFlag.MatchContains | Qt.MatchFlag.MatchRecursive
    )

    for side, wheel in enumerate(view.plant.duk.wheels):
        name = model.bodies[wheel.body].name
        (contact,) = [
            node
            for node in tree_nodes
            if node.text(0).startswith(tr("ground")) and node.toolTip(0) == name
        ]
        displayed = {
            contact.child(i).text(0): contact.child(i).text(1)
            for i in range(contact.childCount())
        }
        assert displayed[tr("predicted_force")] == display(predicted[side])
        assert displayed[tr("plant_force")] == display(
            bundle.trace.channels["contact_forces"].values[0, side].tolist()
        )


def test_b01_evidence_views_are_read_only_and_copyable(window, qt_app):
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    from PySide6.QtWidgets import QAbstractItemView, QTreeWidgetItem

    from duk_workbench.widgets import set_table

    for table in (
        window.run.timeline,
        window.compare.metrics,
        window.verification.acceptance,
    ):
        set_table(table, ["Result"], [("Evidence",)])
        assert table.editTriggers() == QAbstractItemView.EditTrigger.NoEditTriggers
        item = table.item(0, 0)
        assert not item.flags() & Qt.ItemFlag.ItemIsEditable
        table.setCurrentCell(0, 0)
        QTest.keyClick(table, Qt.Key.Key_C, Qt.KeyboardModifier.ControlModifier)
        assert qt_app.clipboard().text() == "Evidence"
    tree = window.model.tree
    item = QTreeWidgetItem(tree, ["Contact", "Evidence"])
    tree.setCurrentItem(item, 1)
    assert tree.editTriggers() == QAbstractItemView.EditTrigger.NoEditTriggers
    QTest.keyClick(tree, Qt.Key.Key_C, Qt.KeyboardModifier.ControlModifier)
    assert "Evidence" in qt_app.clipboard().text()
    assert window.editor.form.schedule.table.editTriggers()


def test_b02_live_plot_cannot_save_or_inspect_another_run(
    window, wait, free_flight, free_bundle, monkeypatch, tmp_path
):
    from PySide6.QtWidgets import QFileDialog

    view = window.run
    view.receive_bundles([("previous", free_bundle)])
    window.editor.form.set_data(free_flight.baseline.to_dict(), "scenario")
    view.enqueue(True)
    wait(view.schedule.isEnabled)
    opened, dialogs = [], []
    view.open_sample = lambda *args: opened.append(args)

    def directory(*args):
        dialogs.append(args)
        return str(tmp_path)

    monkeypatch.setattr(QFileDialog, "getExistingDirectory", directory)
    view.inspect()
    view.save()
    assert not opened and not dialogs
    displayed = view.displayed_id
    assert displayed != "previous" and displayed in view.identity.text()
    assert "synthetic_research_only" in view.identity.toolTip()
    view.command("resume")
    wait(lambda: view.worker is None and displayed in view.bundles)
    view.inspect()
    view.save()
    wait(lambda: (tmp_path / displayed / "trace.npz").exists())
    assert opened[0][0] is view.bundles[displayed]


@pytest.mark.parametrize(
    ("semantics", "values", "expected_x", "expected_y"),
    [
        ("sampled_state", [10, 20, 40], [0, 1, 3], [10, 20, 40]),
        ("held_command", [10, 20, 40], [0, 1, 1, 3, 3], [10, 10, 20, 20, 40]),
        ("interval_mean", [999, 20, 40], [0, 1, 1, 3], [20, 20, 40, 40]),
        (
            "event",
            [[], [{"time": 0.75}], [{"effective_time": 2.5}]],
            [0.75, 2.5],
            [0, 0],
        ),
    ],
)
def test_b03_channel_plot_and_export_share_temporal_geometry(
    qt_app, tmp_path, monkeypatch, semantics, values, expected_x, expected_y, window
):
    from duk_core.simulation.trace import Channel
    from duk_workbench import report
    from duk_workbench.widgets import plot_channel, plot_widget

    time = np.array([0.0, 1.0, 3.0])
    channel = Channel(
        np.array(values, dtype=object if semantics == "event" else float),
        "",
        "",
        semantics,
    )
    plot = plot_widget()
    plot_channel(plot, time, channel, "#007986", "test")
    (item,) = plot.listDataItems()
    np.testing.assert_array_equal(item.xData, expected_x)
    np.testing.assert_array_equal(item.yData, expected_y)
    if semantics == "event":
        assert item.opts["pen"] is None and item.opts["symbol"]
    captured = []
    monkeypatch.setattr(
        report,
        "figure",
        lambda *args, **kwargs: captured.append((list(args[4]), kwargs)),
    )
    report.channel_figure(tmp_path / "trace.png", "run", "test", time, channel)
    assert captured == [
        (list(zip(expected_x, expected_y)), {"markers_only": semantics == "event"})
    ]

    if semantics == "held_command":
        from duk_core.experiments.runner import Evaluation
        from duk_workbench.verification import Evidence

        bundle = run_scenario(load_spec(FREE_FLIGHT).baseline)
        trace = bundle.trace.to_dict()
        trace["time"] = time.tolist()
        trace["channels"] = {
            "tau": {"values": values, "unit": "", "frame": "", "semantics": semantics},
            "events": {
                "values": [[], [], []],
                "unit": "",
                "frame": "",
                "semantics": "event",
            },
            "schedule": {
                "values": [[], [], []],
                "unit": "",
                "frame": "",
                "semantics": "event",
            },
        }
        bundle = replace(bundle, trace=Trace.from_dict(trace))
        window.run.receive_bundles([("test", bundle)])
        window.run.channels.item(0).setSelected(True)
        window.compare.add({"test": bundle})
        window.compare.channels.setCurrentIndex(window.compare.channels.findData("tau"))
        window.verification.receive(
            [Evidence("test", Evaluation("case", bundle, {}), {})]
        )
        window.verification.trace_channels.setCurrentIndex(
            window.verification.trace_channels.findData("tau")
        )
        for widget in (
            window.run.plot,
            window.compare.plot,
            window.verification.trace_plot,
        ):
            (curve,) = widget.listDataItems()
            np.testing.assert_array_equal(curve.xData, expected_x)
            np.testing.assert_array_equal(curve.yData, expected_y)


def test_b04_five_curve_interactive_heartbeat_and_item_reuse(
    window, qt_app, wait, free_flight, record_property
):
    from PySide6.QtCore import Qt, QTimer

    data = free_flight.baseline.to_dict()
    data["duration"] = 0.12
    data["integrator"]["name"] = "euler"
    window.editor.form.set_data(data, "scenario")
    view = window.run
    window.nav.setCurrentRow(1)
    window.resize(1024, 700)
    window.show()
    view.enqueue(True)
    wait(view.schedule.isEnabled)
    tau = next(
        view.channels.item(i)
        for i in range(view.channels.count())
        if view.channels.item(i).data(Qt.ItemDataRole.UserRole) == "tau"
    )
    tau.setSelected(True)
    qt_app.processEvents()
    original = view.plot.listDataItems()
    assert len(original) == 5
    beats = [monotonic()]
    timer = QTimer()
    timer.setInterval(10)
    timer.timeout.connect(lambda: beats.append(monotonic()))
    timer.start()
    try:
        for _ in range(6):
            view.command("step")
        wait(lambda: view.trace.time[-1] >= 0.03)
        assert view.plot.listDataItems() == original
        view.command("resume")
        wait(lambda: view.worker is None)
    finally:
        timer.stop()
    stall = 1000 * max(np.diff([*beats, monotonic()]))
    record_property("max_heartbeat_stall_ms", round(stall, 2))
    print(f"five-curve heartbeat maximum {stall:.2f} ms")
    assert len(beats) >= 2
    assert stall < 100


@pytest.mark.parametrize("workspace", ["run", "verification"])
def test_b05_invalid_spec_stays_in_initiating_workspace(window, wait, workspace):
    from duk_workbench.i18n import tr

    editor = window.editor
    editor.open_path(FREE_FLIGHT, template=True)
    wait(lambda: editor.status.text() == tr("valid"))
    node = editor.form.nodes["experiment.baseline.duration"]
    node.editor.setText("-1")
    view = getattr(window, workspace)
    window.nav.setCurrentRow(window.pages.indexOf(view))
    if workspace == "run":
        view.enqueue(True)
    else:
        view.run(False)
    wait(lambda: tr("duration") in view.status.text())
    assert view.worker is None
    assert editor.preview_stale
    assert window.pages.currentWidget() is view
    view.status.linkActivated.emit("field")
    assert window.pages.currentWidget() is editor
    assert editor.form.tree.currentItem() is node.item


def test_b06_report_reopens_resolved_case_and_step_bundles(
    qt_app, free_flight, tmp_path
):
    from duk_core.experiments.bundle import RunBundle
    from duk_workbench.report import export_report
    from duk_workbench.verification import run_study

    data = thaw(free_flight.data)
    data["baseline"] = free_flight.baseline.to_dict()
    data["baseline"]["integrator"]["name"] = "euler"
    data["variants"] = [
        {
            "name": "strict",
            "overrides": {"duration": 0.01},
            "acceptance": {"energy_drift": {"max": -0.01}},
        }
    ]
    spec = ExperimentSpec.from_dict(data)
    _, record = run_study(spec, "audit", (0.005, 0.0025, 0.00125), Event())
    destination = tmp_path / "report"
    export_report(destination, [record], Event(), channel="tau")
    assert all(
        (destination / f"{record.run_id}--tau-{i}.png").is_file() for i in range(4)
    )
    text = (destination / "report.md").read_text()
    assert "synthetic_research_only" in text
    assert '"duration": 0.01' in text
    assert record.bundle.acceptance_bounds["energy_drift"]["max"] == -0.01
    with (destination / "acceptance.csv").open(newline="", encoding="utf-8") as stream:
        (row,) = csv.DictReader(stream)
    assert float(row["max"]) == -0.01 and row["pass"] == "False"
    case = RunBundle.load(destination / "bundles" / record.run_id)
    assert case.acceptance == {"energy_drift": False}
    for step, bundle in record.refinements.items():
        step_id = record.step_id(step)
        assert f"](bundles/{step_id}/)" in text
        reopened = RunBundle.load(destination / "bundles" / step_id)
        assert reopened.trace.to_dict() == bundle.trace.to_dict()
        assert reopened.rebuild_plant().formulation == bundle.spec.data["formulation"]


def test_b07_failed_job_diagnostic_survives_later_job(
    window, wait, free_flight, monkeypatch
):
    from duk_workbench import run_view
    from duk_workbench.i18n import tr

    original = run_view.run_experiment
    calls = []

    def run(*args, **kwargs):
        calls.append(args)
        if len(calls) == 1:
            raise ValueError("scenario.duration: expected a finite positive number")
        return original(*args, **kwargs)

    monkeypatch.setattr(run_view, "run_experiment", run)
    view = window.run
    view.queue_job(False, free_flight)
    view.queue_job(False, free_flight)
    wait(lambda: view.worker is None and len(view.bundles) == 1)
    view.queue.setCurrentRow(0)
    assert tr("duration") in view.job_status.text()
    assert "scenario.duration" in view.job_status.toolTip()
    assert "expected a finite" not in view.job_status.text()
    view.queue.setCurrentRow(1)
    assert tr("finished") in view.job_status.text()


def test_b08_close_keeps_processing_events_until_worker_finishes(window, wait):
    from PySide6.QtCore import QTimer

    from duk_workbench.workers import Task

    entered, release = Event(), Event()

    def work(_):
        entered.set()
        release.wait(0.45)

    window.show()
    window.hub.start(Task(work))
    wait(entered.is_set)
    QTimer.singleShot(20, release.set)
    start = monotonic()
    try:
        window.close()
        assert monotonic() - start < 0.10
        assert window.hub.active
        wait(lambda: not window.hub.active and not window.isVisible())
    finally:
        release.set()

    from duk_workbench.window import MainWindow

    stalled = MainWindow(ROOT)
    stalled.CLOSE_TIMEOUT_MS = 30
    stalled.show()
    release.clear()
    entered.clear()
    stalled.hub.start(Task(work))
    wait(entered.is_set)
    try:
        stalled.close()
        wait(lambda: not stalled.isVisible())
        assert stalled.hub.active
    finally:
        release.set()
        wait(lambda: not stalled.hub.active)


def test_b09_columns_fit_at_1024_by_700(window, qt_app):
    window.resize(1024, 700)
    window.show()
    qt_app.processEvents()
    editor = window.editor.form.tree
    assert (
        editor.columnViewportPosition(2) + editor.columnWidth(2)
        <= editor.viewport().width()
    )
    assert editor.columnWidth(2) >= 75
    window.nav.setCurrentRow(4)
    qt_app.processEvents()
    model = window.model.tree
    assert model.columnWidth(1) >= 120
    assert (
        model.columnViewportPosition(1) + model.columnWidth(1)
        <= model.viewport().width()
    )


def test_b10_schedule_moves_and_live_edits_have_a_lifecycle(window, wait, free_flight):
    from duk_workbench.i18n import tr

    form = window.editor.form
    form.set_data(free_flight.baseline.to_dict(), "scenario")
    editor = form.schedule
    first = {"time": 0.005, "field": "controller.torque", "value": [0, 0, 0, 0]}
    second = {**first, "value": [0, 0, 1, 0]}
    editor.add(first)
    editor.add(second)
    editor.move_row(-1)
    assert editor.data() == [second, first]
    editor.move_row(1)
    assert editor.data() == [first, second]
    view = window.run
    view.enqueue(True)
    wait(view.schedule.isEnabled)
    view.edit(0.006, "controller.torque", [0, 0, 0.1, 0])
    wait(lambda: tr("pending_edit") in view.schedule.status.text())
    view.command("step")
    view.command("step")
    view.command("step")
    wait(lambda: tr("applied_edit", time="0,01") in view.schedule.status.text())
    assert tr("pending_edit") not in view.schedule.status.text()
    assert any(
        view.timeline.item(row, 1).text() == "0,01"
        for row in range(view.timeline.rowCount())
    )


def test_b11_jump_uses_selected_clock_when_overlay_is_incompatible(window, free_bundle):
    data = free_bundle.trace.to_dict()
    data["channels"]["energy"]["unit"] = "W"
    data["channels"]["events"]["values"][2] = [{"name": "touchdown", "time": 0.014}]
    second = replace(free_bundle, trace=Trace.from_dict(data))
    view = window.compare
    view.add({"a": free_bundle, "b": second})
    view.channels.setCurrentIndex(view.channels.findData("energy"))
    view.alignment.setCurrentIndex(view.alignment.findData("touchdown"))
    assert not view.series
    opened = []
    view.open_sample = lambda bundle, index, run_id: opened.append(
        (bundle, index, run_id)
    )
    view.time.setText("0,001")
    view.jump()
    assert opened == [(second, 3, "b")]


def test_b12_localizes_fields_and_worker_errors(window, free_flight):
    from duk_workbench.i18n import tr

    editor = window.editor.form
    editor.set_data(free_flight.baseline.to_dict(), "scenario")
    item = editor.nodes["scenario.duration"].item
    assert item.text(0) == "Thời lượng (s)"
    assert item.toolTip(0) == "scenario.duration"
    verification = window.verification
    verification.start_study(True, "words", free_flight)
    assert verification.status.text() == tr("choose_steps")
    assert "could not convert" not in verification.status.text()


def test_b13_png_tick_labels_fit_and_csv_preserves_precision(
    qt_app, tmp_path, free_flight
):
    from PySide6.QtGui import QFontMetricsF, QImage, QPainter

    from duk_workbench.report import export_report, tick_layout
    from duk_workbench.verification import run_study

    image = QImage(900, 540, QImage.Format.Format_RGB32)
    painter = QPainter(image)
    metrics = QFontMetricsF(painter.font(), painter.device())
    try:
        axes, x_ticks, y_ticks = tick_layout(
            metrics, 900, 540, (-3e-14, 4e-14), (-1e-150, 2e-150), False
        )
        for (point, label), (next_point, _) in zip(x_ticks, x_ticks[1:]):
            assert point.x() + metrics.horizontalAdvance(label) < next_point.x()
        for point, label in x_ticks:
            assert point.x() >= 0 and point.x() + metrics.horizontalAdvance(label) < 900
        for point, label in y_ticks:
            assert (
                point.x() >= 0
                and point.x() + metrics.horizontalAdvance(label) < axes.left()
            )
    finally:
        painter.end()
    (record,) = run_study(free_flight, "precision", None, Event())
    destination = tmp_path / "precision"
    export_report(destination, [record], Event())
    with (destination / "acceptance.csv").open(newline="", encoding="utf-8") as stream:
        (row,) = csv.DictReader(stream)
    assert float(row["value"]) == record.bundle.metrics["energy_drift"]


def test_relocated_contact_failure_shows_identity_and_feasibility(
    window, wait, free_bundle, tmp_path
):
    from duk_core.experiments.bundle import RunBundle
    from duk_workbench.i18n import tr

    data = free_bundle.trace.to_dict()
    data["metadata"]["terminal_reason"] = "contact_infeasible"
    data["channels"]["events"]["values"][-1] = [
        {
            "name": "contact_infeasible",
            "time": data["time"][-1] + 0.001,
            "feasibility": {"feasible": False, "normal_margin": [-79.89, 4.0]},
        }
    ]
    spec = free_bundle.spec.to_dict()
    for field in ("geometry_path", "parameter_path"):
        target = tmp_path / f"{field}.json"
        target.write_bytes(Path(spec[field]).read_bytes())
        spec[field] = str(target)
    bundle = replace(
        free_bundle, spec=ScenarioSpec.from_dict(spec), trace=Trace.from_dict(data)
    )
    original = tmp_path / "original"
    bundle.save(original)
    moved = tmp_path / "moved"
    original.rename(moved)
    for field in ("geometry_path", "parameter_path"):
        Path(spec[field]).unlink()
    reopened = RunBundle.load(moved)
    window.run.receive_bundles([("moved", reopened)])
    assert tr("contact_infeasible") in window.run.contact.text()
    window.run.open_sample = window.open_sample
    window.run.inspect()
    wait(window.model.sample.isEnabled)
    assert "moved" in window.model.identity.text()
    assert tr("contact_infeasible") in window.model.contact.text()
    assert "-79,89" in window.model.contact.text()


def test_first_use_exposes_template_and_editor_empty_states(window, qt_app):
    from duk_workbench.i18n import tr

    window.show()
    qt_app.processEvents()
    assert window.editor.template_hint.isVisible()
    assert window.editor.templates.hasFocus()
    for page in (window.run, window.verification):
        window.nav.setCurrentRow(window.pages.indexOf(page))
        assert page.empty_state.isVisible()
        assert tr("editor_required") in page.empty_state.text()
        page.empty_state.linkActivated.emit("editor")
        assert window.pages.currentWidget() is window.editor
