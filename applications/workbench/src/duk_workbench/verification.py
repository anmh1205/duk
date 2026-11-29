"""Run core verification studies, browse step traces and export evidence."""

from dataclasses import dataclass
from functools import partial
from pathlib import Path
from uuid import uuid4

import numpy as np
import pyqtgraph as pg
from PySide6.QtWidgets import (
    QComboBox,
    QFileDialog,
    QLabel,
    QLineEdit,
    QTableWidget,
    QVBoxLayout,
    QWidget,
)

from duk_core.experiments.runner import (
    Evaluation,
    RunCancelled,
    run_experiment,
    run_scenario,
)
from duk_core.experiments.schema import ExperimentSpec
from duk_core.metrics.convergence import observed_order_from_errors
from duk_core.metrics.registry import benchmark_registry

from .i18n import display, number, tr
from .widgets import buttons, plot_widget, set_table

CONVERGENCE_METRICS = tuple(
    f"{quantity}_{measure}"
    for quantity in ("pose", "velocity", "energy", "peak_slip", "event_time")
    for measure in ("errors", "order")
)


@dataclass(frozen=True)
class Evidence:
    run_id: str
    evaluation: Evaluation
    refinements: dict
    limits: dict

    @property
    def bundle(self):
        return self.evaluation.bundle

    def step_id(self, step):
        index = sorted(self.refinements, reverse=True).index(step)
        return f"{self.run_id}--h{index + 1}"


def convergence_series(bundle):
    return {
        metric.removesuffix("_errors"): (points, observed_order_from_errors(points))
        for metric, points in bundle.metrics.items()
        if metric.endswith("_errors") and points
    }


def run_study(spec, study_id, steps, cancellation):
    registry = benchmark_registry()
    refinements = {}

    def retain(name, step, bundle):
        refinements.setdefault(name, {})[step] = bundle

    if isinstance(spec, ExperimentSpec):
        declared = steps if steps is not None else spec.data.get("refinement_steps", ())
        entries = run_experiment(
            spec,
            registry=registry,
            steps=steps,
            cancellation=cancellation,
            additional_metrics=CONVERGENCE_METRICS if declared else (),
            on_refinement=retain,
        )
        limits = spec.data["acceptance"]
    else:
        bundle = run_scenario(
            spec,
            registry=registry,
            steps=steps or (),
            cancellation=cancellation,
            metrics=CONVERGENCE_METRICS if steps else (),
            on_refinement=lambda step, bundle: retain("scenario", step, bundle),
        )
        if bundle.terminal_reason == "cancelled":
            raise RunCancelled
        entries, limits = (Evaluation("scenario", bundle, {}),), {}
    return [
        Evidence(
            f"{study_id}--{entry.name}", entry, refinements.get(entry.name, {}), limits
        )
        for entry in entries
    ]


class VerificationView(QWidget):
    def __init__(self, root, hub, get_spec, open_sample):
        super().__init__()
        self.root, self.hub, self.get_spec, self.open_sample = (
            root,
            hub,
            get_spec,
            open_sample,
        )
        self.worker = None
        self.evidence = {}
        self.steps = QLineEdit()
        self.steps.setPlaceholderText(tr("steps"))
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.runs, self.quantities = QComboBox(), QComboBox()
        self.runs.currentIndexChanged.connect(self.show_run)
        self.quantities.currentIndexChanged.connect(self.plot_series)
        self.order = QLabel()
        self.plot = plot_widget()
        self.plot.setLabel("bottom", tr("steps_axis"), units="s")
        self.plot.setLabel("left", tr("error"))
        self.plot.setLogMode(x=True, y=True)
        self.plot.showGrid(x=True, y=True, alpha=0.2)
        self.acceptance = QTableWidget()
        layout = QVBoxLayout(self)
        layout.addLayout(
            buttons(
                ("benchmark", lambda: self.run(False)),
                ("refinement", lambda: self.run(True)),
                ("cancel", self.cancel),
                ("export", self.export),
            )
        )
        layout.addWidget(self.steps)
        layout.addWidget(self.status)
        selector = buttons(("jump", self.inspect))
        selector.insertWidget(0, self.runs)
        selector.insertWidget(1, self.quantities)
        layout.addLayout(selector)
        layout.addWidget(self.order)
        layout.addWidget(self.plot, 1)
        layout.addWidget(self.acceptance)

    def run(self, refine):
        if self.worker is not None:
            return
        self.get_spec(partial(self.start_study, refine, self.steps.text()))

    def start_study(self, refine, steps_text, spec):
        if self.worker is not None:
            return
        steps = None
        if refine:
            try:
                steps = tuple(
                    float(item.replace(",", ".")) for item in steps_text.split()
                )
                if not steps and isinstance(spec, ExperimentSpec):
                    steps = tuple(spec.data.get("refinement_steps", ()))
                if len(steps) < 3:
                    raise ValueError(tr("choose_steps"))
            except ValueError as exc:
                self.status.setText(str(exc))
                return
        self.status.setText(tr("running"))
        study_id = uuid4().hex[:12]
        self.worker = self.hub.task(
            lambda token: run_study(spec, study_id, steps, token),
            result=self.receive,
            error=self.status.setText,
            stopped=lambda: self.status.setText(tr("cancelled")),
        )
        self.worker.finished.connect(self.clear_worker)

    def clear_worker(self):
        self.worker = None

    def cancel(self):
        if self.worker is not None:
            self.worker.cancel()

    def receive(self, entries):
        for evidence in entries:
            self.evidence[evidence.run_id] = evidence
            self.runs.addItem(evidence.run_id)
        self.runs.setCurrentIndex(self.runs.count() - 1)
        self.status.setText(tr("finished"))

    def show_run(self):
        record = self.evidence.get(self.runs.currentText())
        if record is None:
            return
        set_table(
            self.acceptance,
            [tr("metric"), tr("threshold"), tr("value"), tr("result")],
            [
                (
                    metric,
                    display(record.limits[metric]),
                    display(record.bundle.metrics[metric]),
                    tr("pass" if passed else "fail"),
                )
                for metric, passed in record.evaluation.acceptance.items()
            ],
        )
        self.quantities.clear()
        self.quantities.addItems(convergence_series(record.bundle))
        self.plot_series()

    def plot_series(self):
        self.plot.clear()
        self.order.clear()
        record = self.evidence.get(self.runs.currentText())
        if record is None:
            return
        series = convergence_series(record.bundle).get(self.quantities.currentText())
        if series is None:
            return
        points, order = series
        points = [
            (step, error) for step, error in points if error is not None and error > 0
        ]
        self.order.setText(f"{tr('order')} · {number(order)}")
        if not points:
            self.order.setText(tr("no_points"))
            return
        x, y = np.asarray(points).T
        item = self.plot.plot(
            x,
            y,
            symbol="o",
            symbolSize=10,
            pen=pg.mkPen("#51b6c5", width=2),
            data=list(x),
            symbolBrush="#51b6c5",
        )
        item.sigPointsClicked.connect(
            lambda _item, selected, _event: self.inspect_step(
                record, float(selected[0].data())
            )
        )

    def inspect_step(self, record, step):
        if bundle := record.refinements.get(step):
            self.open_sample(bundle, len(bundle.trace.time) - 1)

    def inspect(self):
        if record := self.evidence.get(self.runs.currentText()):
            self.open_sample(record.bundle, len(record.bundle.trace.time) - 1)

    def export(self):
        from .report import export_report

        if not self.evidence:
            self.status.setText(tr("no_report"))
            return
        folder = QFileDialog.getExistingDirectory(self, tr("export"), str(self.root))
        if folder:
            path = Path(folder) / f"duk-verification-{uuid4().hex[:12]}"
            evidence = tuple(self.evidence.values())
            self.hub.task(
                lambda token: export_report(path, evidence, token),
                result=lambda _: self.status.setText(tr("saved", path=path)),
                error=self.status.setText,
            )
