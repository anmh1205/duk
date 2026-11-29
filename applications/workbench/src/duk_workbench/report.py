"""Write verification reports with round-trippable numeric data."""

import csv
import json
import math
from tempfile import TemporaryDirectory

from PySide6.QtCore import QLineF, QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QImage, QPainter, QPen

from duk_core.experiments.runner import RunCancelled
from duk_core.experiments.schema import thaw

from .i18n import number, tr
from .verification import convergence_series


def figure(path, title, x_label, y_label, points, *, log_scale=False):
    image = QImage(900, 540, QImage.Format.Format_RGB32)
    image.fill(Qt.GlobalColor.white)
    painter = QPainter(image)
    try:
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setPen(QColor("#152833"))
        painter.drawText(QPointF(90, 35), title)
        painter.drawText(QPointF(400, 517), x_label)
        painter.save()
        painter.translate(24, 300)
        painter.rotate(-90)
        painter.drawText(QPointF(0, 0), y_label)
        painter.restore()
        rows = (
            [
                (math.log10(h), math.log10(e))
                for h, e in points
                if e is not None and e > 0
            ]
            if log_scale
            else list(points)
        )
        if not rows:
            painter.drawText(QPointF(90, 85), tr("no_points"))
        else:
            x, y = zip(*rows, strict=True)

            def limits(values):
                low, high = min(values), max(values)
                margin = 0.14 if log_scale else 0.05 * (high - low or abs(high) or 1)
                return low - margin, high + margin

            x_min, x_max = limits(x)
            y_min, y_max = limits(y)

            def labels(value):
                return number(10**value if log_scale else value)

            axes = QRectF(120, 65, 725, 385)
            for n in range(6):
                fraction = n / 5
                gx, gy = (
                    axes.left() + axes.width() * fraction,
                    axes.bottom() - axes.height() * fraction,
                )
                painter.setPen(QColor("#e1e9ed"))
                painter.drawLine(QLineF(gx, axes.top(), gx, axes.bottom()))
                painter.drawLine(QLineF(axes.left(), gy, axes.right(), gy))
                painter.setPen(QColor("#152833"))
                painter.drawText(
                    QPointF(gx - 23, axes.bottom() + 22),
                    labels(x_min + fraction * (x_max - x_min)),
                )
                painter.drawText(
                    QPointF(34, gy + 4),
                    labels(y_min + fraction * (y_max - y_min)),
                )
            painter.drawRect(axes)
            painter.setPen(QPen(QColor("#007986"), 2.0))
            previous = None
            for h, error in rows:
                point = QPointF(
                    axes.left() + axes.width() * (h - x_min) / (x_max - x_min),
                    axes.bottom() - axes.height() * (error - y_min) / (y_max - y_min),
                )
                if previous is not None:
                    painter.drawLine(QLineF(previous, point))
                painter.drawEllipse(point, 4, 4)
                previous = point
    finally:
        painter.end()
    if not image.save(str(path)):
        raise OSError(str(path))


def export_report(destination, evidence, cancellation):
    with TemporaryDirectory(
        dir=destination.parent, prefix=".duk-verification-"
    ) as staging:
        from pathlib import Path

        directory = Path(staging)
        lines = [f"# {tr('report_summary')}", ""]
        with (
            (directory / "acceptance.csv").open(
                "w", newline="", encoding="utf-8"
            ) as acceptance,
            (directory / "convergence.csv").open(
                "w", newline="", encoding="utf-8"
            ) as convergence,
        ):
            accept, refine = csv.writer(acceptance), csv.writer(convergence)
            accept.writerow(["run_id", "metric", "min", "max", "value", "pass"])
            refine.writerow(
                [
                    "run_id",
                    "step_run_id",
                    "quantity",
                    "step_s",
                    "error",
                    "observed_order",
                ]
            )
            for record in evidence:
                if cancellation.is_set():
                    raise RunCancelled
                lines.extend(
                    (
                        f"## {record.run_id}",
                        "",
                        f"`{record.bundle.terminal_reason}`",
                        "",
                        f"| {tr('metric')} | {tr('threshold')} | {tr('value')} | {tr('result')} |",
                        "| --- | --- | --- | --- |",
                    )
                )
                for metric, passed in record.evaluation.acceptance.items():
                    bounds = record.limits[metric]
                    value = record.bundle.metrics[metric]
                    accept.writerow(
                        [
                            record.run_id,
                            metric,
                            bounds.get("min"),
                            bounds.get("max"),
                            value,
                            passed,
                        ]
                    )
                    threshold = json.dumps(thaw(bounds), ensure_ascii=False)
                    lines.append(
                        f"| {metric} | `{threshold}` | `{value}` | {tr('pass' if passed else 'fail')} |"
                    )
                lines.extend(
                    (
                        "",
                        f"### {tr('provenance')}",
                        "",
                        "```json",
                        json.dumps(
                            thaw(record.bundle.provenance), indent=2, ensure_ascii=False
                        ),
                        "```",
                        "",
                    )
                )
                if record.refinements:
                    lines.append(
                        f"| {tr('run_id')} | {tr('steps_axis')} (s) | {tr('sample')} |"
                    )
                    lines.append("| --- | --- | --- |")
                    for step, bundle in sorted(
                        record.refinements.items(), reverse=True
                    ):
                        lines.append(
                            f"| {record.step_id(step)} | {step!r} | {len(bundle.trace.time) - 1} |"
                        )
                    lines.append("")
                series = convergence_series(record.bundle)
                for quantity, (points, order) in series.items():
                    if cancellation.is_set():
                        raise RunCancelled
                    filename = f"{record.run_id}--{quantity}.png"
                    for step, error in points:
                        refine.writerow(
                            [
                                record.run_id,
                                record.step_id(step),
                                quantity,
                                step,
                                error,
                                order,
                            ]
                        )
                    figure(
                        directory / filename,
                        f"{quantity} · {tr('order')} {number(order)}",
                        f"{tr('steps_axis')} (s)",
                        tr("error"),
                        points,
                        log_scale=True,
                    )
                    lines.extend((f"![{quantity}]({filename})", ""))
                if not series:
                    trace = record.bundle.trace
                    energy = trace.channels["energy"]
                    filename = f"{record.run_id}--energy.png"
                    figure(
                        directory / filename,
                        tr("energy"),
                        tr("time"),
                        f"{tr('energy')} ({energy.unit})",
                        zip(trace.time, energy.values, strict=True),
                    )
                    lines.extend((f"![{tr('energy')}]({filename})", ""))
        (directory / "report.md").write_text("\n".join(lines), encoding="utf-8")
        if cancellation.is_set():
            raise RunCancelled
        directory.rename(destination)
