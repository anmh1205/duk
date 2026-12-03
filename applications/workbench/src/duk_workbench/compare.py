"""Overlay compatible traces on the same time or event reference."""

from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QSignalBlocker, Qt
from PySide6.QtWidgets import (
    QComboBox,
    QFileDialog,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from duk_core.experiments.bundle import RunBundle

from .i18n import (
    display,
    literal,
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
    diff,
    plot_channel,
    plot_widget,
    set_table,
)


def event_name(event):
    return event.get("name", event.get("field"))


def sample_clock(bundle, run_id, event):
    if event is None:
        return bundle.trace.time, 0.0
    match = next((item for item in bundle.events if event_name(item) == event), None)
    if match is None:
        raise ValueError(tr("no_event", run=run_id, event=tr(event)))
    offset = -match.get("time", match.get("effective_time"))
    return bundle.trace.time + offset, offset


def aligned_channels(runs, name, event=None):
    series = []
    signature = None
    for run_id, bundle in runs.items():
        channel = bundle.trace.channels.get(name)
        if channel is None:
            raise ValueError(tr("no_channel", run=run_id, channel=tr(name)))
        actual = (
            channel.unit,
            channel.frame,
            channel.semantics,
            channel.values.shape[1:] if channel.semantics != "event" else (),
        )
        if signature is not None and actual != signature:
            raise ValueError(tr("incompatible", channel=tr(name), run=run_id))
        signature = actual
        time, _ = sample_clock(bundle, run_id, event)
        series.append((run_id, time, channel))
    return series


class CompareView(QWidget):
    def __init__(self, root, hub, open_sample):
        super().__init__()
        self.root, self.hub, self.open_sample = root, hub, open_sample
        self.runs = {}
        self.channels, self.alignment, self.run_selector = (
            QComboBox(),
            QComboBox(),
            QComboBox(),
        )
        self.time = QLineEdit("0")
        self.time.setPlaceholderText(tr("time"))
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.plot = plot_widget()
        self.plot.addLegend()
        self.plot.setLabel("bottom", tr("time"))
        self.metrics = EvidenceTable()
        self.identity = QLabel()
        self.identity.setWordWrap(True)
        self.identity.setTextInteractionFlags(
            Qt.TextInteractionFlag.TextSelectableByMouse
        )
        self.diff = QPlainTextEdit()
        self.diff.setReadOnly(True)
        tabs = QTabWidget()
        tabs.addTab(self.plot, tr("channels"))
        tabs.addTab(self.metrics, tr("metric"))
        tabs.addTab(self.diff, tr("spec_diff"))
        layout = QVBoxLayout(self)
        layout.addLayout(buttons(("load_bundle", self.load), ("remove", self.remove)))
        overlay = buttons()
        overlay.addWidget(self.channels)
        overlay.addWidget(self.alignment)
        layout.addLayout(overlay)
        controls = buttons(("jump", self.jump))
        controls.insertWidget(0, self.run_selector)
        controls.insertWidget(1, self.time)
        layout.addLayout(controls)
        layout.addWidget(self.identity)
        layout.addWidget(self.status)
        layout.addWidget(tabs)
        self.channels.currentIndexChanged.connect(self.redraw)
        self.alignment.currentIndexChanged.connect(self.redraw)
        self.run_selector.currentIndexChanged.connect(self.show_diff)
        self.series = []

    def load(self):
        folder = QFileDialog.getExistingDirectory(
            self, tr("load_bundle"), str(self.root / "data" / "results")
        )
        if not folder:
            return
        path = Path(folder)

        def read(cancellation):
            paths = (
                [path]
                if (path / "trace.npz").is_file()
                else sorted(file.parent for file in path.glob("*/trace.npz"))
            )
            if not paths:
                return {}
            return {
                item.name
                if item == path
                else f"{path.name}/{item.name}": RunBundle.load(item)
                for item in paths
                if not cancellation.is_set()
            }

        def receive(bundles):
            if bundles:
                self.add(bundles)
            else:
                self.status.setText(tr("no_bundle"))

        self.hub.task(
            read,
            result=receive,
            error=lambda error: show_diagnostic(self.status, error, "load_error"),
        )

    def add(self, bundles):
        for name, bundle in bundles.items():
            run_id = name
            suffix = 2
            while run_id in self.runs:
                run_id = f"{name} ({suffix})"
                suffix += 1
            self.runs[run_id] = bundle
        self.refresh()

    def remove(self):
        self.runs.pop(self.run_selector.currentText(), None)
        self.refresh()

    def refresh(self):
        channels = sorted(
            {name for bundle in self.runs.values() for name in bundle.trace.channels}
        )
        events = sorted(
            {
                event_name(event)
                for bundle in self.runs.values()
                for event in bundle.events
            }
        )
        with (
            QSignalBlocker(self.channels),
            QSignalBlocker(self.alignment),
            QSignalBlocker(self.run_selector),
        ):
            selected_channel = self.channels.currentData()
            self.channels.clear()
            for channel in channels:
                self.channels.addItem(tr(channel), channel)
                self.channels.setItemData(
                    self.channels.count() - 1, channel, Qt.ItemDataRole.ToolTipRole
                )
            if selected_channel in channels:
                self.channels.setCurrentIndex(self.channels.findData(selected_channel))
            selected_event = self.alignment.currentData()
            self.alignment.clear()
            self.alignment.addItem(tr("align_time"))
            for event in events:
                self.alignment.addItem(f"{tr('align_event')} · {tr(event)}", event)
                self.alignment.setItemData(
                    self.alignment.count() - 1, event, Qt.ItemDataRole.ToolTipRole
                )
            if selected_event in events:
                self.alignment.setCurrentIndex(self.alignment.findData(selected_event))
            self.run_selector.clear()
            self.run_selector.addItems(self.runs)
            self.run_selector.setCurrentIndex(len(self.runs) - 1)
        self.show_metrics()
        self.show_diff()
        self.redraw()

    def show_metrics(self):
        headings = [tr("metric")]
        for index, (name, bundle) in enumerate(self.runs.items()):
            headings.append(
                run_identity(
                    bundle.provenance.get("run_id", name), bundle.trace, bundle
                )
            )
            if index:
                headings.append(f"{tr('delta')} · {name}")
        rows = []
        metrics = sorted(
            {name for bundle in self.runs.values() for name in bundle.metrics}
        )
        for name in metrics:
            values = [bundle.metrics.get(name) for bundle in self.runs.values()]
            row = [quantity_label(name), display(values[0])]
            for value in values[1:]:
                delta = (
                    value - values[0]
                    if type(value) in (int, float) and type(values[0]) in (int, float)
                    else None
                )
                row.extend((display(value), display(delta)))
            rows.append(row)
        set_table(self.metrics, headings, rows, field_ids=metrics)

    def show_diff(self):
        if not self.runs or self.run_selector.currentText() not in self.runs:
            self.diff.clear()
            self.identity.clear()
            return
        left, right = next(iter(self.runs)), self.run_selector.currentText()
        bundle = self.runs[right]
        self.identity.setText(
            run_identity(bundle.provenance.get("run_id", right), bundle.trace, bundle)
        )
        self.identity.setToolTip(parameter_status(bundle.trace, bundle) or "")
        self.diff.setPlainText(
            diff(
                self.runs[left].spec.to_dict(),
                self.runs[right].spec.to_dict(),
                left,
                right,
            )
        )

    def redraw(self):
        self.plot.clear()
        self.status.clear()
        self.series = []
        try:
            self.series = aligned_channels(
                self.runs, self.channels.currentData(), self.alignment.currentData()
            )
        except ValueError as exc:
            self.status.setText(str(exc))
            return
        for index, (run_id, time, channel) in enumerate(self.series):
            bundle = self.runs[run_id]
            offset = time[0] - bundle.trace.time[0] if len(time) else 0.0
            plot_channel(
                self.plot, time, channel, pg.intColor(index), run_id, offset=offset
            )
        if self.series:
            self.plot.setLabel(
                "left",
                self.channels.currentText(),
                units=tr(self.series[0][2].unit) or None,
            )

    def jump(self):
        try:
            target = float(literal(self.time.text()))
            if not np.isfinite(target):
                raise ValueError
        except (TypeError, ValueError):
            self.status.setText(tr("invalid_value"))
            return
        selected = self.run_selector.currentText()
        bundle = self.runs.get(selected)
        if bundle is None:
            self.status.setText(tr("no_bundle"))
            return
        try:
            time, _ = sample_clock(bundle, selected, self.alignment.currentData())
        except ValueError as exc:
            self.status.setText(str(exc))
            return
        index = int(np.argmin(np.abs(time - target)))
        if self.series:
            self.redraw()
            self.plot.addItem(pg.InfiniteLine(pos=time[index], angle=90))
        self.status.setText(f"{tr('sample')} {index} · {number(time[index])} s")
        self.open_sample(bundle, index, bundle.provenance.get("run_id", selected))
