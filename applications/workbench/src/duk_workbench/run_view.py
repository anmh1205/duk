"""Sequential run queue, interactive controls, and live trace browsing."""

from collections import deque
from functools import partial
from uuid import uuid4

import numpy as np
import pyqtgraph as pg
from PySide6.QtWidgets import (
    QComboBox,
    QFileDialog,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QSplitter,
    QTableWidget,
    QVBoxLayout,
    QWidget,
)

from duk_core.experiments.runner import prepare_session, run_experiment
from duk_core.experiments.schema import ExperimentSpec, ScenarioSpec
from duk_core.metrics.registry import benchmark_registry

from .i18n import display, literal, number, tr
from .scenario import ScheduleEdit
from .widgets import buttons, numeric_channels, plot_channel, plot_widget, set_table
from .workers import RunThread, Task


class RunView(QWidget):
    def __init__(self, root, hub, get_spec, open_sample):
        super().__init__()
        self.results = root / "data" / "results"
        self.hub, self.get_spec, self.open_sample = hub, get_spec, open_sample
        self.pending, self.bundles = deque(), {}
        self.worker = None
        self.trace = None
        self.queue = QListWidget()
        self.queue.setMaximumHeight(130)
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.time = QLineEdit()
        self.time.setPlaceholderText(tr("time"))
        self.saved_runs = QComboBox()
        self.saved_runs.currentIndexChanged.connect(self.show_bundle)
        self.channels = QListWidget()
        self.channels.itemSelectionChanged.connect(self.redraw)
        self.channels.setMaximumWidth(190)
        self.plot = plot_widget()
        self.plot.setLabel("bottom", tr("time"))
        self.plot.addLegend()
        self.timeline = QTableWidget()
        self.timeline.setMaximumHeight(180)
        self.schedule = ScheduleEdit(self.edit)
        self.schedule.setEnabled(False)
        layout = QVBoxLayout(self)
        layout.addLayout(
            buttons(
                ("batch", lambda: self.enqueue(False)),
                ("interactive", lambda: self.enqueue(True)),
            )
        )
        layout.addWidget(self.queue)
        controls = buttons(
            ("step", partial(self.command, "step")),
            ("pause", partial(self.command, "pause")),
            ("resume", partial(self.command, "resume")),
            ("cancel", self.cancel),
            ("until", self.run_until),
        )
        controls.addWidget(self.time)
        layout.addLayout(controls)
        layout.addWidget(self.schedule)
        layout.addWidget(self.status)
        bundle_actions = buttons(("save_bundle", self.save), ("jump", self.inspect))
        bundle_actions.insertWidget(0, self.saved_runs)
        layout.addLayout(bundle_actions)
        panel = QSplitter()
        panel.addWidget(self.channels)
        panel.addWidget(self.plot)
        panel.setStretchFactor(1, 1)
        layout.addWidget(panel, 1)
        layout.addWidget(self.timeline)

    def enqueue(self, interactive):
        self.get_spec(partial(self.queue_job, interactive))

    def queue_job(self, interactive, spec):
        run_id = uuid4().hex[:12]
        item = QListWidgetItem(f"{run_id} · {tr('queued')}")
        self.queue.addItem(item)
        self.pending.append((run_id, item, spec, interactive))
        self.next_job()

    def next_job(self):
        if self.worker is not None or not self.pending or self.hub.closing:
            return
        run_id, item, spec, interactive = self.pending.popleft()
        item.setText(f"{run_id} · {tr('running')}")
        self.status.setText(tr("running"))
        registry = benchmark_registry()
        if isinstance(spec, ExperimentSpec) and not interactive:

            def batch(cancellation):
                return [
                    (f"{run_id}-{entry.name}", entry.bundle)
                    for entry in run_experiment(
                        spec, registry=registry, cancellation=cancellation
                    )
                ]

            worker = Task(batch)
            worker.result.connect(self.receive_bundles)

            def stopped():
                item.setText(f"{run_id} · {tr('cancelled')}")
                self.status.setText(tr("cancelled"))

            worker.stopped.connect(stopped)
        else:
            options = {}
            if isinstance(spec, ExperimentSpec):
                baseline = spec.baseline.to_dict()
                baseline["seed"] = spec.data["seeds"][0]
                options = {
                    "metrics": spec.data["metrics"],
                    "metric_settings": spec.data.get("metric_settings"),
                }
                spec = ScenarioSpec.from_dict(baseline)
            worker = RunThread(
                spec,
                interactive=interactive,
                prepare=partial(prepare_session, registry=registry, **options),
            )
            worker.snapshot.connect(self.receive_snapshot)
            worker.schedule_error.connect(self.schedule.status.setText)
            worker.result.connect(
                lambda bundle: self.receive_bundles([(run_id, bundle)])
            )
        worker.error.connect(self.status.setText)

        def update_status(entries):
            state = (
                "cancelled"
                if entries[-1][1].terminal_reason == "cancelled"
                else "finished"
            )
            item.setText(f"{run_id} · {tr(state)}")

        if isinstance(worker, Task):
            worker.result.connect(update_status)
        else:
            worker.result.connect(lambda bundle: update_status([(run_id, bundle)]))
        worker.error.connect(lambda _error: item.setText(f"{run_id} · {tr('failed')}"))
        worker.finished.connect(self.job_finished)
        self.worker = self.hub.start(worker)

    def job_finished(self):
        self.worker = None
        self.schedule.setEnabled(False)
        self.next_job()

    def command(self, action, *args):
        if isinstance(self.worker, RunThread):
            self.worker.submit(action, *args)

    def run_until(self):
        try:
            value = float(literal(self.time.text()))
            if not np.isfinite(value) or value < 0:
                raise ValueError
        except (TypeError, ValueError):
            self.status.setText(tr("invalid_value"))
            return
        self.command("until", value)

    def cancel(self):
        if self.worker is not None:
            self.worker.cancel()

    def edit(self, time, field, value):
        self.command("schedule", time, field, value)

    def receive_snapshot(self, snapshot):
        self.schedule.setEnabled(snapshot.status == "paused")
        self.schedule.suggest_time(snapshot.time)
        self.status.setText(f"{tr(snapshot.status)} · {number(snapshot.time)} s")
        self.show_trace(snapshot.trace)

    def receive_bundles(self, entries):
        for run_id, bundle in entries:
            self.bundles[run_id] = bundle
            self.saved_runs.addItem(run_id)
        self.saved_runs.setCurrentIndex(self.saved_runs.count() - 1)

    def show_bundle(self):
        if bundle := self.bundles.get(self.saved_runs.currentText()):
            self.status.setText(tr(bundle.terminal_reason))
            self.show_trace(bundle.trace)

    def show_trace(self, trace):
        self.trace = trace
        channels = trace.channels
        names = numeric_channels(channels)
        old = [self.channels.item(i).text() for i in range(self.channels.count())]
        selected = {item.text() for item in self.channels.selectedItems()}
        if names != old:
            self.channels.blockSignals(True)
            self.channels.clear()
            self.channels.addItems(names)
            self.channels.setSelectionMode(QListWidget.SelectionMode.MultiSelection)
            for index, name in enumerate(names):
                self.channels.item(index).setSelected(name in (selected or {"energy"}))
            self.channels.blockSignals(False)
        events = [
            (
                event.get("effective_time", event.get("time")),
                event.get("requested_time", event.get("time")),
                event.get("field", event.get("name")),
                event.get("value"),
                event.get("source", ""),
            )
            for channel in ("events", "schedule")
            for row in channels[channel].values
            for event in row
        ]
        set_table(
            self.timeline,
            [
                tr("requested"),
                tr("effective"),
                tr("event"),
                tr("value"),
                tr("provenance"),
            ],
            [
                (number(req), number(eff), tr(name), display(value), tr(source))
                for eff, req, name, value, source in sorted(
                    events, key=lambda event: event[0]
                )
            ],
        )
        self.redraw()

    def redraw(self):
        if self.trace is None:
            return
        self.plot.clear()
        channels = self.trace.channels
        for i, item in enumerate(self.channels.selectedItems()):
            name = item.text()
            channel = channels[name]
            plot_channel(
                self.plot,
                self.trace.time,
                channel,
                pg.intColor(i),
                f"{name} ({channel.unit})",
            )

    def save(self):
        run_id = self.saved_runs.currentText()
        bundle = self.bundles.get(run_id)
        if bundle is None:
            self.status.setText(tr("no_bundle"))
            return
        self.results.mkdir(parents=True, exist_ok=True)
        folder = QFileDialog.getExistingDirectory(
            self, tr("save_bundle"), str(self.results)
        )
        if folder:
            from pathlib import Path

            path = Path(folder) / run_id
            self.hub.task(
                lambda _: bundle.save(path),
                result=lambda _: self.status.setText(tr("saved", path=path)),
                error=self.status.setText,
            )

    def inspect(self):
        if bundle := self.bundles.get(self.saved_runs.currentText()):
            self.open_sample(bundle, len(bundle.trace.time) - 1)
        else:
            self.status.setText(tr("no_bundle"))
