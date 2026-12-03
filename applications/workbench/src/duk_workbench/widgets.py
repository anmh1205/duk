"""Shared widgets for browsing numeric traces."""

import difflib
import json
from collections.abc import Mapping
from dataclasses import replace
from html import escape

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtGui import QKeySequence
from PySide6.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QTreeWidget,
)

from .i18n import display, number, tr


def buttons(*actions):
    row = QHBoxLayout()
    for key, action in actions:
        button = QPushButton(tr(key))
        button.clicked.connect(lambda _checked=False, trigger=action: trigger())
        row.addWidget(button)
    return row


def json_text(value):
    return json.dumps(value, indent=2, ensure_ascii=False, sort_keys=True)


def diff(left, right, left_id, right_id):
    return "\n".join(
        difflib.unified_diff(
            json_text(left).splitlines(),
            json_text(right).splitlines(),
            fromfile=left_id,
            tofile=right_id,
            lineterm="",
        )
    )


def fit_columns(header):
    header.setStretchLastSection(False)
    header.setSectionResizeMode(QHeaderView.ResizeMode.Stretch)


class EvidenceTable(QTableWidget):
    def __init__(self):
        super().__init__()
        self.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        fit_columns(self.horizontalHeader())

    def keyPressEvent(self, event):
        if event.matches(QKeySequence.StandardKey.Copy):
            rows = {}
            for index in sorted(
                self.selectedIndexes(), key=lambda i: (i.row(), i.column())
            ):
                rows.setdefault(index.row(), []).append(index.data() or "")
            QApplication.clipboard().setText(
                "\n".join("\t".join(row) for row in rows.values())
            )
            return
        super().keyPressEvent(event)


class EvidenceTree(QTreeWidget):
    def __init__(self):
        super().__init__()
        self.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        header = self.header()
        header.setSectionResizeMode(QHeaderView.ResizeMode.Interactive)
        header.setStretchLastSection(True)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.setColumnWidth(0, round(self.viewport().width() * 0.6))

    def keyPressEvent(self, event):
        if event.matches(QKeySequence.StandardKey.Copy):
            rows = [
                "\t".join(item.text(i) for i in range(self.columnCount()))
                for item in self.selectedItems()
            ]
            QApplication.clipboard().setText("\n".join(rows))
            return
        super().keyPressEvent(event)


def set_table(table, headings, rows, *, field_ids=()):
    table.clearContents()
    table.setColumnCount(len(headings))
    table.setHorizontalHeaderLabels(headings)
    table.setRowCount(len(rows))
    for row, values in enumerate(rows):
        for column, value in enumerate(values):
            item = QTableWidgetItem(str(value))
            item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
            item.setToolTip(field_ids[row] if column == 0 and field_ids else str(value))
            table.setItem(row, column, item)


class LocalizedAxis(pg.AxisItem):
    def tickStrings(self, values, scale, spacing):
        if self.logMode:
            with np.errstate(over="ignore", under="ignore"):
                return [number(np.power(10.0, value) * scale) for value in values]
        return [number(value * scale) for value in values]


def plot_widget(**options):
    widget = pg.PlotWidget(
        enableMenu=False,
        axisItems={
            axis: LocalizedAxis(orientation=axis) for axis in ("left", "bottom")
        },
        **options,
    )
    widget.getPlotItem().autoBtn.setToolTip(tr("auto_range"))
    return widget


def editor_hint():
    label = QLabel(f"{tr('editor_required')} <a href='editor'>{tr('go_editor')}</a>")
    label.setWordWrap(True)
    return label


def show_validation_error(label, issue):
    text = escape(issue.text)
    if issue.path:
        text += f" · <a href='field'>{tr('go_field')}</a>"
    label.setText(text)
    label.setToolTip(issue.path)
    label.setProperty("field_summary", issue.summary)


def event_rows(time, channel, *, offset=0):
    for tick, row in zip(time, channel.values, strict=True):
        items = row if isinstance(row, list) else (() if row is None else (row,))
        for event in items:
            instant = (
                event.get("effective_time", event.get("time", tick - offset))
                if isinstance(event, Mapping)
                else tick - offset
            )
            yield instant + offset, event


def channel_series(time, channel, *, offset=0):
    """Convert trace samples to plotted vertices on the supplied clock."""
    if channel.semantics == "event":
        x = np.array([stamp for stamp, _ in event_rows(time, channel, offset=offset)])
        return x, np.zeros((len(x), 1))
    if not len(time):
        components = int(np.prod(channel.values.shape[1:]))
        return time, np.empty((0, components))
    values = channel.values.reshape(len(time), -1)
    if channel.semantics == "held_command":
        return np.repeat(time, 2)[1:], np.repeat(values, 2, axis=0)[:-1]
    if channel.semantics == "interval_mean":
        return np.repeat(time, 2)[1:-1], np.repeat(values[1:], 2, axis=0)
    return time, values


def plot_channel(plot, time, channel, color, label, *, offset=0, items=()):
    x, values = channel_series(time, channel, offset=offset)
    markers = channel.semantics == "event"
    if not items:
        items = [
            plot.plot(
                name=label if values.shape[1] == 1 else f"{label} [{component}]",
                pen=None if markers else pg.mkPen(color, width=1.4),
                symbolBrush=color,
                symbolPen=None,
                symbolSize=6,
            )
            for component in range(values.shape[1])
        ]
    for item, series in zip(items, values.T, strict=True):
        item.setData(x, series, symbol="o" if markers or len(x) == 1 else None)
    return items


def contact_failure(time, channels, index=None):
    events = channels.get("events")
    if events is not None:
        if index is not None:
            time, rows = time[index : index + 1], events.values[index : index + 1]
        else:
            rows = events.values
        for tick, row in zip(time, rows, strict=True):
            for event in row or ():
                if event.get("name") == "contact_infeasible":
                    return event.get("time", tick), event.get("feasibility") or {}
    return None


def contact_summary(failure):
    if failure is None:
        return ""
    stamp, report = failure
    summary = tr("contact_at", status=tr("contact_infeasible"), time=number(stamp))
    if "normal_margin" in report:
        summary += f" · {tr('normal_margin')} {display(report['normal_margin'])}"
    return summary


def save_run_bundle(bundle, path, run_id):
    replace(bundle, provenance={**bundle.provenance, "run_id": run_id}).save(path)
