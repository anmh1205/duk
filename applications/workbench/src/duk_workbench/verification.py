"""Run core verification studies, browse step traces and export evidence."""

from dataclasses import dataclass
from functools import partial
from pathlib import Path
from uuid import uuid4

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QSignalBlocker, Qt
from PySide6.QtWidgets import (
    QComboBox,
    QFileDialog,
    QLabel,
    QLineEdit,
    QTabWidget,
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
from duk_core.metrics.registry import benchmark_registry

from .i18n import (
    display,
    number,
    parameter_status,
    quantity_label,
    run_identity,
    show_diagnostic,
    tr,
)
from .widgets import (
    EvidenceTable,
    buttons,
    editor_hint,
    plot_channel,
    plot_widget,
    set_table,
    show_validation_error,
)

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

    @property
    def bundle(self):
        return self.evaluation.bundle

    @property
    def verdict(self):
        if self.bundle.terminal_reason == "contact_infeasible":
            return "fail"
        if not self.bundle.acceptance:
            return "not_evaluated"
        return "pass" if all(self.bundle.acceptance.values()) else "fail"

    def step_id(self, step):
        index = sorted(self.refinements, reverse=True).index(step)
        return f"{self.run_id}--h{index + 1}"


def convergence_series(bundle):
    return {
        metric.removesuffix("_errors"): (
            points,
            bundle.metrics.get(f"{metric.removesuffix('_errors')}_order"),
        )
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
        entries = (Evaluation("scenario", bundle, {}),)
    return [
        Evidence(f"{study_id}--{entry.name}", entry, refinements.get(entry.name, {}))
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
        self.empty_state = editor_hint()
        self.identity = QLabel()
        self.identity.setWordWrap(True)
        self.identity.setTextInteractionFlags(
            Qt.TextInteractionFlag.TextSelectableByMouse
        )
        self.order = QLabel()
        self.plot = plot_widget()
        self.plot.setLabel("bottom", tr("steps_axis"), units="s")
        self.plot.setLabel("left", tr("error"))
        self.plot.setLogMode(x=True, y=True)
        self.plot.showGrid(x=True, y=True, alpha=0.2)
        self.trace_plot = plot_widget()
        self.trace_plot.setLabel("bottom", tr("time"))
        self.trace_plot.addLegend()
        self.trace_channels = QComboBox()
        self.trace_channels.currentIndexChanged.connect(self.plot_trace)
        trace_panel = QWidget()
        trace_layout = QVBoxLayout(trace_panel)
        trace_layout.addWidget(self.trace_channels)
        trace_layout.addWidget(self.trace_plot)
        convergence_panel = QWidget()
        convergence_layout = QVBoxLayout(convergence_panel)
        convergence_layout.addWidget(self.quantities)
        convergence_layout.addWidget(self.order)
        convergence_layout.addWidget(self.plot)
        tabs = QTabWidget()
        tabs.addTab(convergence_panel, tr("refinement"))
        tabs.addTab(trace_panel, tr("channels"))
        self.acceptance = EvidenceTable()
        layout = QVBoxLayout(self)
        layout.addWidget(self.empty_state)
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
        layout.addLayout(selector)
        layout.addWidget(self.identity)
        layout.addWidget(tabs, 1)
        layout.addWidget(self.acceptance)

    def run(self, refine):
        if self.worker is not None:
            return
        self.status.setText(tr("validating"))
        self.status.setToolTip("")
        self.get_spec(
            partial(self.start_study, refine, self.steps.text()),
            on_error=partial(show_validation_error, self.status),
        )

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
                if (
                    len(steps) < 3
                    or any(not np.isfinite(step) or step <= 0 for step in steps)
                    or any(
                        not np.isclose(a, 2 * b, rtol=1e-12, atol=0)
                        for a, b in zip(steps, steps[1:])
                    )
                ):
                    raise ValueError
            except ValueError:
                self.status.setText(tr("choose_steps"))
                self.steps.setFocus()
                return
        self.empty_state.hide()
        self.status.setText(tr("running"))
        study_id = uuid4().hex[:12]
        self.worker = self.hub.task(
            lambda token: run_study(spec, study_id, steps, token),
            result=self.receive,
            error=partial(show_diagnostic, self.status),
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
        bundle = record.bundle
        identity = run_identity(record.run_id, bundle.trace, bundle)
        self.identity.setText(f"{identity} · {tr('verdict')} · {tr(record.verdict)}")
        self.identity.setToolTip(parameter_status(bundle.trace, bundle) or "")
        metrics = list(bundle.acceptance)
        set_table(
            self.acceptance,
            [tr("metric"), tr("threshold"), tr("value"), tr("result")],
            [
                (
                    quantity_label(metric),
                    display(bundle.acceptance_bounds[metric]),
                    display(bundle.metrics[metric]),
                    tr("pass" if bundle.acceptance[metric] else "fail"),
                )
                for metric in metrics
            ],
            field_ids=metrics,
        )
        with QSignalBlocker(self.quantities), QSignalBlocker(self.trace_channels):
            self.quantities.clear()
            for quantity in convergence_series(bundle):
                self.quantities.addItem(quantity_label(quantity), quantity)
                self.quantities.setItemData(
                    self.quantities.count() - 1, quantity, Qt.ItemDataRole.ToolTipRole
                )
            selection = self.trace_channels.currentData()
            self.trace_channels.clear()
            for name in bundle.trace.channels:
                self.trace_channels.addItem(tr(name), name)
                self.trace_channels.setItemData(
                    self.trace_channels.count() - 1, name, Qt.ItemDataRole.ToolTipRole
                )
            self.trace_channels.setCurrentIndex(
                self.trace_channels.findData(selection or "energy")
            )
        self.plot_series()
        self.plot_trace()

    def plot_trace(self):
        self.trace_plot.clear()
        record = self.evidence.get(self.runs.currentText())
        name = self.trace_channels.currentData()
        if record is not None and name is not None:
            trace = record.bundle.trace
            channel = trace.channels[name]
            plot_channel(self.trace_plot, trace.time, channel, "#51b6c5", tr(name))
            self.trace_plot.setLabel("left", tr(name), units=tr(channel.unit) or None)

    def plot_series(self):
        self.plot.clear()
        self.order.clear()
        record = self.evidence.get(self.runs.currentText())
        if record is None:
            return
        series = convergence_series(record.bundle).get(self.quantities.currentData())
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
            hoverable=True,
            tip=lambda _x, _y, step: (
                run_identity(
                    record.step_id(step),
                    record.refinements[step].trace,
                    record.refinements[step],
                )
                if step in record.refinements
                else ""
            ),
            symbolBrush="#51b6c5",
        )
        item.sigPointsClicked.connect(
            lambda _item, selected, _event: self.inspect_step(
                record, float(selected[0].data())
            )
        )

    def inspect_step(self, record, step):
        if bundle := record.refinements.get(step):
            self.open_sample(bundle, len(bundle.trace.time) - 1, record.step_id(step))

    def inspect(self):
        if record := self.evidence.get(self.runs.currentText()):
            self.open_sample(
                record.bundle, len(record.bundle.trace.time) - 1, record.run_id
            )

    def export(self):
        from .report import export_report

        if not self.evidence:
            self.status.setText(tr("no_report"))
            return
        folder = QFileDialog.getExistingDirectory(self, tr("export"), str(self.root))
        if folder:
            path = Path(folder) / f"duk-verification-{uuid4().hex[:12]}"
            evidence = tuple(self.evidence.values())
            channel = self.trace_channels.currentData()
            self.hub.task(
                lambda token: export_report(path, evidence, token, channel=channel),
                result=lambda _: self.status.setText(tr("saved", path=path)),
                error=lambda error: show_diagnostic(self.status, error, "save_error"),
            )
