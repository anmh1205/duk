"""Shared widgets for browsing numeric traces."""

import difflib
import json

import numpy as np
import pyqtgraph as pg
from PySide6.QtWidgets import QHBoxLayout, QPushButton, QTableWidgetItem

from .i18n import number, tr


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


def set_table(table, headings, rows):
    table.clearContents()
    table.setColumnCount(len(headings))
    table.setHorizontalHeaderLabels(headings)
    table.setRowCount(len(rows))
    for row, values in enumerate(rows):
        for column, value in enumerate(values):
            table.setItem(row, column, QTableWidgetItem(str(value)))
    table.resizeColumnsToContents()


class LocalizedAxis(pg.AxisItem):
    def tickStrings(self, values, scale, spacing):
        if self.logMode:
            with np.errstate(over="ignore", under="ignore"):
                return [number(np.power(10.0, value) * scale) for value in values]
        return [number(value * scale) for value in values]


def plot_widget(**options):
    return pg.PlotWidget(
        axisItems={
            axis: LocalizedAxis(orientation=axis) for axis in ("left", "bottom")
        },
        **options,
    )


def numeric_channels(channels):
    return [name for name, channel in channels.items() if channel.semantics != "event"]


def plot_channel(plot, time, channel, color, label):
    values = channel.values.reshape(len(time), -1)
    for component, series in enumerate(values.T):
        name = label if values.shape[1] == 1 else f"{label} [{component}]"
        item = plot.plot(
            time,
            series,
            pen=pg.mkPen(color, width=1.4),
            name=name,
            autoDownsample=True,
            downsampleMethod="peak",
        )
        item.setClipToView(True)
