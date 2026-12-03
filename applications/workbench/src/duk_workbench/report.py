"""Write verification reports with portable run bundles and precise numeric data."""

import csv
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

from PySide6.QtCore import QLineF, QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFontMetricsF, QImage, QPainter, QPen

from duk_core.experiments.runner import RunCancelled
from duk_core.experiments.schema import thaw

from .i18n import number, parameter_status, quantity_label, run_identity, tr
from .verification import convergence_series
from .widgets import channel_series, save_run_bundle


def tick_layout(metrics, width, height, x_limits, y_limits, log_scale):
    def labels(bounds, count):
        low, high = bounds
        ticks = [low + (high - low) * i / (count - 1) for i in range(count)]
        return [number(10**value if log_scale else value) for value in ticks]

    y_labels = labels(y_limits, 6)
    measure = metrics.horizontalAdvance
    for count in range(6, 1, -1):
        x_labels = labels(x_limits, count)
        left = max(48 + max(map(measure, y_labels)), 14 + measure(x_labels[0]) / 2)
        right = width - 14 - measure(x_labels[-1]) / 2
        spacing = (right - left) / (count - 1)
        if all(
            (measure(a) + measure(b)) / 2 + 10 <= spacing
            for a, b in zip(x_labels, x_labels[1:])
        ):
            break

    top, bottom = 78, height - 4 * metrics.height()
    axes = QRectF(left, top, right - left, bottom - top)
    x_ticks = [
        (
            QPointF(
                left + i * spacing - measure(label) / 2, bottom + metrics.height() + 4
            ),
            label,
        )
        for i, label in enumerate(x_labels)
    ]
    y_ticks = [
        (
            QPointF(
                left - 9 - measure(label),
                bottom - i * axes.height() / 5 + metrics.ascent() / 3,
            ),
            label,
        )
        for i, label in enumerate(y_labels)
    ]
    return axes, x_ticks, y_ticks


def figure(
    path, title, x_label, y_label, points, *, log_scale=False, markers_only=False
):
    image = QImage(900, 540, QImage.Format.Format_RGB32)
    image.fill(Qt.GlobalColor.white)
    painter = QPainter(image)
    try:
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setPen(QColor("#152833"))
        metrics = QFontMetricsF(painter.font(), image)
        painter.drawText(
            QRectF(32, 12, 836, 52),
            Qt.AlignmentFlag.AlignCenter | Qt.TextFlag.TextWordWrap,
            title,
        )
        painter.drawText(
            QRectF(40, 500, 820, 30), Qt.AlignmentFlag.AlignCenter, x_label
        )
        painter.save()
        painter.translate(23, 270)
        painter.rotate(-90)
        painter.drawText(
            QRectF(-195, -15, 390, 26), Qt.AlignmentFlag.AlignCenter, y_label
        )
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
            painter.drawText(
                QPointF(90, 85), tr("no_points" if log_scale else "no_samples")
            )
        else:
            x, y = zip(*rows, strict=True)

            def limits(values):
                low, high = min(values), max(values)
                margin = 0.14 if log_scale else 0.05 * (high - low or abs(high) or 1)
                return low - margin, high + margin

            x_limits, y_limits = limits(x), limits(y)
            axes, x_ticks, y_ticks = tick_layout(
                metrics, image.width(), image.height(), x_limits, y_limits, log_scale
            )
            painter.setPen(QColor("#e1e9ed"))
            for point, label in x_ticks:
                gx = point.x() + metrics.horizontalAdvance(label) / 2
                painter.drawLine(QLineF(gx, axes.top(), gx, axes.bottom()))
            for index, _ in enumerate(y_ticks):
                gy = axes.bottom() - index * axes.height() / (len(y_ticks) - 1)
                painter.drawLine(QLineF(axes.left(), gy, axes.right(), gy))
            painter.setPen(QColor("#152833"))
            for point, label in (*x_ticks, *y_ticks):
                painter.drawText(point, label)
            painter.drawRect(axes)
            painter.setPen(QPen(QColor("#007986"), 2.0))
            x_min, x_max = x_limits
            y_min, y_max = y_limits
            previous = None
            for h, error in rows:
                point = QPointF(
                    axes.left() + axes.width() * (h - x_min) / (x_max - x_min),
                    axes.bottom() - axes.height() * (error - y_min) / (y_max - y_min),
                )
                if previous is not None and not markers_only:
                    painter.drawLine(QLineF(previous, point))
                if markers_only or log_scale or len(rows) == 1:
                    painter.drawEllipse(point, 4, 4)
                previous = point
    finally:
        painter.end()
    if not image.save(str(path)):
        raise OSError(str(path))


def channel_figure(path, title, name, time, channel, *, component=None):
    x, values = channel_series(time, channel)
    label = tr(name)
    if component is not None:
        label += f" [{component}]"
    if channel.unit:
        label += f" ({tr(channel.unit)})"
    figure(
        path,
        title,
        tr("time"),
        label,
        zip(x, values[:, component or 0], strict=True),
        markers_only=channel.semantics == "event",
    )


def check_cancelled(cancellation):
    if cancellation.is_set():
        raise RunCancelled


def write_case(directory, record, accept, refine, cancellation, channel_name):
    bundle = record.bundle
    status = parameter_status(bundle.trace, bundle)
    identity = run_identity(record.run_id, bundle.trace, bundle)
    relative = f"bundles/{record.run_id}"
    save_run_bundle(bundle, directory / relative, record.run_id)
    lines = [
        f"## {record.run_id}",
        "",
        f"{tr('parameter_status')} · `{status or tr('missing')}`",
        f"{tr('verdict')} · {tr(record.verdict)} · `{bundle.terminal_reason}`",
        f"[{tr('load_bundle')} {record.run_id}]({relative}/)",
        "",
        f"| {tr('metric')} | {tr('threshold')} | {tr('value')} | {tr('result')} |",
        "| --- | --- | --- | --- |",
    ]
    for metric, passed in bundle.acceptance.items():
        bounds = bundle.acceptance_bounds[metric]
        value = bundle.metrics[metric]
        accept.writerow(
            [
                record.run_id,
                metric,
                bounds.get("min"),
                bounds.get("max"),
                value,
                passed,
                status,
            ]
        )
        threshold = json.dumps(thaw(bounds), ensure_ascii=False)
        lines.append(
            f"| {metric} | `{threshold}` | `{value}` | {tr('pass' if passed else 'fail')} |"
        )
    for key, details in (
        ("resolved", bundle.spec.to_dict()),
        ("metric_settings", bundle.metric_settings),
        ("provenance", bundle.provenance),
    ):
        lines.extend(
            (
                "",
                f"### {tr(key)}",
                "",
                "```json",
                json.dumps(thaw(details), indent=2, ensure_ascii=False),
                "```",
            )
        )

    if record.refinements:
        lines.extend(
            (
                "",
                f"### {tr('verification_bundles')}",
                "",
                f"| {tr('run_id')} | {tr('steps_axis')} (s) | {tr('sample')} | {tr('parameter_status')} |",
                "| --- | --- | --- | --- |",
            )
        )
        for step, step_bundle in sorted(record.refinements.items(), reverse=True):
            check_cancelled(cancellation)
            step_id = record.step_id(step)
            relative = f"bundles/{step_id}"
            save_run_bundle(step_bundle, directory / relative, step_id)
            step_status = parameter_status(step_bundle.trace, step_bundle)
            lines.append(
                f"| [{step_id}]({relative}/) | {step!r} | {len(step_bundle.trace.time) - 1} | `{step_status or tr('missing')}` |"
            )

    lines.append("")
    series = convergence_series(bundle)
    for quantity, (points, order) in series.items():
        check_cancelled(cancellation)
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
                    status,
                ]
            )
        figure(
            directory / filename,
            f"{identity}\n{quantity_label(quantity)} · {tr('order')} {number(order)}",
            f"{tr('steps_axis')} (s)",
            tr("error"),
            points,
            log_scale=True,
        )
        lines.extend((f"![{quantity}]({filename})", ""))
    trace = bundle.trace
    if not series or channel_name not in (None, "energy"):
        name = channel_name if channel_name in trace.channels else "energy"
        channel = trace.channels[name]
        components = math.prod(channel.values.shape[1:])
        for component in range(components):
            check_cancelled(cancellation)
            suffix = f"-{component}" if components > 1 else ""
            filename = f"{record.run_id}--{name}{suffix}.png"
            channel_figure(
                directory / filename,
                identity,
                name,
                trace.time,
                channel,
                component=component if suffix else None,
            )
            lines.extend((f"![{tr(name)}{suffix}]({filename})", ""))
    return lines


def export_report(destination, evidence, cancellation, *, channel=None):
    with TemporaryDirectory(
        dir=destination.parent, prefix=".duk-verification-"
    ) as staging:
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
            accept.writerow(
                ["run_id", "metric", "min", "max", "value", "pass", "parameter_status"]
            )
            refine.writerow(
                [
                    "run_id",
                    "step_run_id",
                    "quantity",
                    "step_s",
                    "error",
                    "observed_order",
                    "parameter_status",
                ]
            )
            for record in evidence:
                check_cancelled(cancellation)
                lines.extend(
                    write_case(directory, record, accept, refine, cancellation, channel)
                )

        (directory / "report.md").write_text("\n".join(lines), encoding="utf-8")
        check_cancelled(cancellation)
        directory.rename(destination)
