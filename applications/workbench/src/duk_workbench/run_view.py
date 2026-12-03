"""Sequential run queue, interactive controls, and live trace browsing."""

from collections import Counter, deque
from dataclasses import dataclass
from functools import partial
from pathlib import Path
from uuid import uuid4

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QSignalBlocker, Qt, QTimer
from PySide6.QtWidgets import (
    QComboBox,
    QFileDialog,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from duk_core.experiments.runner import prepare_session, run_experiment
from duk_core.experiments.schema import ExperimentSpec, ScenarioSpec
from duk_core.metrics.registry import benchmark_registry

from .i18n import (
    display,
    literal,
    number,
    parameter_status,
    run_identity,
    show_diagnostic,
    tr,
)
from .scenario import ScheduleEdit
from .widgets import (
    EvidenceTable,
    buttons,
    contact_failure,
    contact_summary,
    editor_hint,
    plot_channel,
    plot_widget,
    save_run_bundle,
    set_table,
    show_validation_error,
)
from .workers import RunThread, Task


@dataclass
class Job:
    run_id: str
    item: QListWidgetItem
    spec: ExperimentSpec | ScenarioSpec
    interactive: bool
    state: str = "queued"
    error: str = ""


CHANNEL_ID = Qt.ItemDataRole.UserRole


class RunView(QWidget):
    def __init__(self, root, hub, get_spec, open_sample):
        super().__init__()
        self.results = root / "data" / "results"
        self.hub, self.get_spec, self.open_sample = hub, get_spec, open_sample
        self.pending, self.jobs, self.bundles = deque(), {}, {}
        self.worker = self.live_id = self.live_snapshot = self.displayed_id = None
        self.schedule_edits = []
        self.schedule_diagnostic = ""
        self.trace = None
        self.trace_channels = {}
        self.curves = {}
        self.timeline_rows = None
        self.frame = QTimer(self, interval=33)
        self.frame.timeout.connect(self.poll_snapshot)
        self.queue = QListWidget()
        self.queue.setMaximumHeight(84)
        self.queue.currentItemChanged.connect(self.show_job)
        self.job_status = QLabel()
        self.job_status.setWordWrap(True)
        self.job_status.hide()
        self.empty_state = editor_hint()
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.identity = QLabel()
        self.identity.setWordWrap(True)
        self.identity.setTextInteractionFlags(
            Qt.TextInteractionFlag.TextSelectableByMouse
        )
        self.contact = QLabel()
        self.contact.setWordWrap(True)
        self.contact.hide()
        self.time = QLineEdit()
        self.time.setPlaceholderText(tr("time"))
        self.saved_runs = QComboBox()
        self.saved_runs.setPlaceholderText(tr("live_runs"))
        self.saved_runs.currentIndexChanged.connect(self.show_bundle)
        self.channels = QListWidget()
        self.channels.setSelectionMode(QListWidget.SelectionMode.MultiSelection)
        self.channels.itemSelectionChanged.connect(self.redraw)
        self.channels.setMaximumWidth(190)
        self.plot = plot_widget()
        self.plot.setLabel("bottom", tr("time"))
        self.plot.addLegend()
        self.timeline = EvidenceTable()
        self.timeline.setMaximumHeight(130)
        self.schedule = ScheduleEdit(self.edit)
        self.schedule.setEnabled(False)
        layout = QVBoxLayout(self)
        layout.addWidget(self.empty_state)
        layout.addLayout(
            buttons(
                ("batch", lambda: self.enqueue(False)),
                ("interactive", lambda: self.enqueue(True)),
            )
        )
        layout.addWidget(self.queue)
        layout.addWidget(self.job_status)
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
        self.bundle_buttons = [bundle_actions.itemAt(i).widget() for i in range(2)]
        bundle_actions.insertWidget(0, self.saved_runs)
        layout.addLayout(bundle_actions)
        layout.addWidget(self.identity)
        layout.addWidget(self.contact)
        panel = QSplitter()
        panel.addWidget(self.channels)
        panel.addWidget(self.plot)
        panel.setStretchFactor(1, 1)
        layout.addWidget(panel, 1)
        layout.addWidget(self.timeline)
        self.update_bundle_actions()

    def enqueue(self, interactive):
        self.status.setText(tr("validating"))
        self.status.setToolTip("")
        self.get_spec(
            partial(self.queue_job, interactive),
            on_error=partial(show_validation_error, self.status),
        )

    def queue_job(self, interactive, spec):
        if self.hub.closing:
            return
        self.empty_state.hide()
        self.status.clear()
        run_id = uuid4().hex[:12]
        item = QListWidgetItem()
        item.setData(CHANNEL_ID, run_id)
        job = Job(run_id, item, spec, interactive)
        self.jobs[run_id] = job
        self.update_job(job, "queued")
        self.queue.addItem(item)
        self.queue.setCurrentItem(item)
        self.pending.append(job)
        self.next_job()

    def show_job(self, *_):
        item = self.queue.currentItem()
        job = self.jobs.get(item.data(CHANNEL_ID)) if item is not None else None
        self.job_status.setVisible(job is not None)
        if job is None:
            self.job_status.clear()
        elif job.error:
            show_diagnostic(self.job_status, job.error)
        else:
            self.job_status.setText(tr(job.state))
            self.job_status.setToolTip("")

    def update_job(self, job, state, error=""):
        job.state, job.error = state, error
        job.item.setText(f"{job.run_id} · {tr(state)}")
        self.show_job()

    def next_job(self):
        if self.worker is not None or not self.pending or self.hub.closing:
            return
        job = self.pending.popleft()
        run_id, spec = job.run_id, job.spec
        self.update_job(job, "running")
        registry = benchmark_registry()
        if isinstance(spec, ExperimentSpec) and not job.interactive:

            def batch(cancellation):
                return [
                    (f"{run_id}--{entry.name}", entry.bundle)
                    for entry in run_experiment(
                        spec, registry=registry, cancellation=cancellation
                    )
                ]

            worker = Task(batch)
            worker.result.connect(
                partial(self.complete_job, job), Qt.ConnectionType.QueuedConnection
            )
            worker.stopped.connect(
                partial(self.update_job, job, "cancelled"),
                Qt.ConnectionType.QueuedConnection,
            )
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
                interactive=job.interactive,
                prepare=partial(prepare_session, registry=registry, **options),
            )
            self.live_id = run_id
            self.live_snapshot = None
            self.schedule_edits.clear()
            self.schedule_diagnostic = ""
            self.schedule.status.clear()
            worker.schedule_error.connect(self.show_schedule_error)
            worker.schedule_accepted.connect(self.schedule_accepted)
            worker.result.connect(
                partial(self.complete_session, job), Qt.ConnectionType.QueuedConnection
            )
            self.frame.start()
        worker.error.connect(
            partial(self.update_job, job, "failed"), Qt.ConnectionType.QueuedConnection
        )
        worker.finished.connect(self.job_finished)
        self.worker = self.hub.start(worker)

    def complete_session(self, job, bundle):
        self.complete_job(job, [(job.run_id, bundle)])

    def complete_job(self, job, entries):
        if self.hub.closing:
            return
        reasons = {bundle.terminal_reason for _, bundle in entries}
        state = next(
            (
                reason
                for reason in ("cancelled", "contact_infeasible")
                if reason in reasons
            ),
            "finished",
        )
        self.update_job(job, state)
        self.receive_bundles(entries)

    def job_finished(self):
        self.frame.stop()
        live_id = self.live_id
        self.worker = self.live_id = self.live_snapshot = None
        self.schedule.setEnabled(False)
        if not self.hub.closing and live_id is not None and live_id not in self.bundles:
            index = self.saved_runs.findText(live_id)
            if index >= 0:
                self.saved_runs.removeItem(index)
            if not self.saved_runs.count():
                self.displayed_id = self.trace = None
                self.trace_channels = {}
                self.channels.clear()
                self.plot.clear()
                self.curves.clear()
                self.identity.clear()
                self.contact.hide()
                self.timeline.setRowCount(0)
                self.timeline_rows = None
                self.update_bundle_actions()
        self.next_job()

    def command(self, action, *args):
        if isinstance(self.worker, RunThread) and not self.hub.closing:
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

    def show_schedule_error(self, message):
        self.schedule_diagnostic = message
        show_diagnostic(self.schedule.status, message)

    def schedule_accepted(self, edit):
        if not self.hub.closing:
            self.schedule_edits.append(edit)
            self.schedule_diagnostic = ""
            self.show_timeline()

    def poll_snapshot(self):
        if not self.hub.closing and isinstance(self.worker, RunThread):
            if snapshot := self.worker.take_snapshot():
                self.receive_snapshot(snapshot)

    def receive_snapshot(self, snapshot):
        first = self.live_snapshot is None
        self.live_snapshot = snapshot
        if first:
            with QSignalBlocker(self.saved_runs):
                self.saved_runs.addItem(self.live_id)
                self.saved_runs.setCurrentIndex(self.saved_runs.count() - 1)
        if self.saved_runs.currentText() == self.live_id:
            self.show_bundle()

    def receive_bundles(self, entries):
        with QSignalBlocker(self.saved_runs):
            for run_id, bundle in entries:
                self.bundles[run_id] = bundle
                if self.saved_runs.findText(run_id) < 0:
                    self.saved_runs.addItem(run_id)
            if entries:
                self.saved_runs.setCurrentIndex(
                    self.saved_runs.findText(entries[-1][0])
                )
        self.show_bundle()

    def show_bundle(self):
        run_id = self.saved_runs.currentText()
        bundle = self.bundles.get(run_id)
        live = (
            run_id == self.live_id and self.live_snapshot is not None and bundle is None
        )
        self.schedule.setEnabled(live and self.live_snapshot.status == "paused")
        if bundle is not None:
            trace, state = bundle.trace, bundle.terminal_reason
        elif live:
            snapshot = self.live_snapshot
            self.schedule.suggest_time(snapshot.time)
            trace, state = snapshot.trace, snapshot.status
        else:
            return
        self.displayed_id = run_id
        self.identity.setText(
            f"{run_identity(run_id, trace, bundle)} · {tr(state)} · {number(trace.time[-1])} s"
        )
        self.identity.setToolTip(parameter_status(trace, bundle) or "")
        self.update_bundle_actions()
        self.show_trace(trace)

    def update_bundle_actions(self):
        ready = self.displayed_id in self.bundles
        for button in self.bundle_buttons:
            button.setEnabled(ready)
            button.setToolTip("" if ready else tr("live_bundle"))

    def show_trace(self, trace):
        self.trace, self.trace_channels = trace, trace.channels
        names = list(self.trace_channels)
        old = [
            self.channels.item(i).data(CHANNEL_ID) for i in range(self.channels.count())
        ]
        selected = {item.data(CHANNEL_ID) for item in self.channels.selectedItems()}
        if names != old:
            with QSignalBlocker(self.channels):
                self.channels.clear()
                for name in names:
                    item = QListWidgetItem(tr(name), self.channels)
                    item.setData(CHANNEL_ID, name)
                    item.setToolTip(name)
                    item.setSelected(name in (selected or {"energy"}))
        warning = contact_summary(contact_failure(trace.time, self.trace_channels))
        if not warning and trace.terminal_reason == "contact_infeasible":
            warning = tr("contact_infeasible")
        self.contact.setText(warning)
        self.contact.setVisible(bool(warning))
        self.show_timeline()
        self.redraw()

    def show_timeline(self):
        channels = self.trace_channels
        if not channels:
            return
        events = [
            (
                event.get("effective_time", event.get("time")),
                event.get("requested_time", event.get("time")),
                event.get("field", event.get("name")),
                event.get("value"),
                event.get("source", ""),
            )
            for name in ("events", "schedule")
            if name in channels
            for row in channels[name].values
            for event in row
        ]
        rows = [
            (
                number(req),
                number(eff),
                tr(name),
                display(value),
                tr(source),
                tr("applied_edit", time=number(eff)) if source == "user" else "",
            )
            for eff, req, name, value, source in sorted(
                events, key=lambda event: event[0]
            )
        ]
        if self.displayed_id == self.live_id:
            applied = Counter(
                (req, field) for _, req, field, _, source in events if source == "user"
            )
            pending = []
            for req, field, value in self.schedule_edits:
                if applied[req, field]:
                    applied[req, field] -= 1
                else:
                    pending.append((req, field, value))
            pending_label = tr(
                "unapplied_edit"
                if self.displayed_id in self.bundles
                else "pending_edit"
            )
            rows.extend(
                (number(req), "—", tr(field), display(value), tr("user"), pending_label)
                for req, field, value in pending
            )
            if not self.schedule_diagnostic:
                last = next(
                    (
                        eff
                        for eff, _, _, _, source in reversed(events)
                        if source == "user"
                    ),
                    None,
                )
                messages = [f"{pending_label} ({len(pending)})"] if pending else []
                if last is not None:
                    messages.append(tr("applied_edit", time=number(last)))
                self.schedule.status.setText(" · ".join(messages))
                self.schedule.status.setToolTip("")
        if rows != self.timeline_rows:
            self.timeline_rows = rows
            set_table(
                self.timeline,
                [
                    tr(key)
                    for key in (
                        "requested",
                        "effective",
                        "event",
                        "value",
                        "provenance",
                        "status",
                    )
                ],
                rows,
            )

    def redraw(self):
        if self.trace is None:
            return
        selected = [item.data(CHANNEL_ID) for item in self.channels.selectedItems()]
        time = self.trace.time
        active = {}
        for i, name in enumerate(selected):
            channel = self.trace_channels[name]
            shape = channel.values.shape[1:]
            key = (name, shape, channel.unit, channel.semantics, i)
            label = f"{tr(name)} ({tr(channel.unit)})" if channel.unit else tr(name)
            active[key] = plot_channel(
                self.plot,
                time,
                channel,
                pg.intColor(i),
                label,
                items=self.curves.pop(key, ()),
            )
        for items in self.curves.values():
            for item in items:
                self.plot.removeItem(item)
        self.curves = active

    def save(self):
        run_id = self.displayed_id
        bundle = self.bundles.get(run_id)
        if bundle is None:
            self.status.setText(tr("live_bundle" if run_id else "no_bundle"))
            return
        folder = QFileDialog.getExistingDirectory(
            self, tr("save_bundle"), str(self.results)
        )
        if folder:
            path = Path(folder) / run_id
            self.hub.task(
                lambda _: save_run_bundle(bundle, path, run_id),
                result=lambda _: self.status.setText(tr("saved", path=path)),
                error=lambda error: show_diagnostic(self.status, error, "save_error"),
            )

    def inspect(self):
        if bundle := self.bundles.get(self.displayed_id):
            self.open_sample(bundle, len(bundle.trace.time) - 1, self.displayed_id)
        else:
            self.status.setText(tr("live_bundle" if self.displayed_id else "no_bundle"))
