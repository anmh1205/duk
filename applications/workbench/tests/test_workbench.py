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
    assert node.item.text(2).startswith(f"{path}:")

    node.editor.setText("1,6580627893946132")
    form.schedule.add(
        {"time": -0.001, "field": "plant.friction", "value": [0.65, 0.65]}
    )
    editor.validate()
    wait(
        lambda: form.schedule.toolTip().startswith(
            "experiment.baseline.schedule[0].time:"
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
    wait(lambda: "duplicate JSON field" in editor.status.text())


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
    view.schedule.field.setCurrentText(edit["field"])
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
            assert window.close()
            assert terminated.is_set()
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
    view.channels.setCurrentText("energy")
    assert view.status.text() == tr("incompatible", run="bad", channel="energy")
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
    view.open_sample = lambda bundle, index: opened.append((bundle, index))
    view.time.setText("0,001")
    view.jump()
    assert opened == [(second, 3)]


def test_verification_matches_core_order_and_opens_refinement(
    window, wait, free_flight, tmp_path
):
    from duk_workbench.i18n import number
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
    view.quantities.setCurrentText("pose")
    order = record.bundle.metrics["pose_order"]
    assert order is not None and number(order) in view.order.text()
    assert view.acceptance.rowCount() == 1
    assert view.acceptance.item(0, 0).text() == "energy_drift"

    opened = []
    view.open_sample = lambda bundle, index: opened.append((bundle, index))
    (item,) = view.plot.listDataItems()
    point = item.scatter.points()[0]
    item.sigPointsClicked.emit(item, [point], None)
    step = float(point.data())
    underlying = record.refinements[step]
    assert opened == [(underlying, len(underlying.trace.time) - 1)]

    report = tmp_path / "evidence"
    export_report(report, [record], Event())
    with (report / "convergence.csv").open(newline="", encoding="utf-8") as stream:
        rows = [row for row in csv.DictReader(stream) if row["quantity"] == "pose"]
    assert [(float(row["step_s"]), float(row["error"])) for row in rows] == list(
        record.bundle.metrics["pose_errors"]
    )
    assert all(float(row["observed_order"]) == order for row in rows)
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
            node for node in tree_nodes if node.text(0) == f"{tr('ground')} · {name}"
        ]
        displayed = {
            contact.child(i).text(0): contact.child(i).text(1)
            for i in range(contact.childCount())
        }
        assert displayed[tr("predicted_force")] == display(predicted[side])
        assert displayed[tr("plant_force")] == display(
            bundle.trace.channels["contact_forces"].values[0, side].tolist()
        )
