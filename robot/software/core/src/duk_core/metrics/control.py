"""Tracking, effort and controller behavior on variable sample grids."""

import numpy as np


def _intervals(time, values):
    time, values = np.asarray(time), np.asarray(values)
    if (
        time.ndim != 1
        or len(time) == 0
        or values.ndim == 0
        or len(values) != len(time)
        or not np.isfinite(time).all()
        or not np.isfinite(values).all()
        or np.any(np.diff(time) <= 0)
    ):
        raise ValueError("Expected finite samples on a strictly increasing time grid")
    return np.diff(time), values


def tracking_rms(time, error, *, held=False):
    """Integrate squared error of linear segments, or left-held commands."""
    dt, error = _intervals(time, error)
    square = error.reshape(len(error), -1)
    if not len(dt):
        return float(np.linalg.norm(square[0]))
    left, right = square[:-1], square[1:]
    interval = left**2 if held else (left**2 + left * right + right**2) / 3
    return float(np.sqrt(dt @ np.sum(interval, axis=1) / np.sum(dt)))


def settling_time(time, signal, threshold):
    """Time after which absolute error remains within threshold in this trace."""
    _, signal = _intervals(time, signal)
    if signal.ndim != 1 or not np.isfinite(threshold) or threshold <= 0:
        raise ValueError(
            "Settling time requires a scalar signal and positive threshold"
        )
    outside = np.flatnonzero(np.abs(signal) > threshold)
    if not len(outside):
        return float(time[0])
    i = outside[-1]
    if i == len(signal) - 1:
        return None
    boundary = np.copysign(threshold, signal[i])
    alpha = (boundary - signal[i]) / (signal[i + 1] - signal[i])
    return float(time[i] + alpha * (time[i + 1] - time[i]))


def effort_rms(time, torque):
    return tracking_rms(time, torque, held=True)


def effort_peak(torque):
    return float(np.max(np.abs(torque), initial=0))


def saturation_time(time, reports):
    return float(
        np.diff(time)
        @ [bool(report and report["saturated"]) for report in reports[:-1]]
    )


def fallback_time(time, reports):
    return float(
        np.diff(time)
        @ [bool(report and report["mode"] == "fallback") for report in reports[:-1]]
    )


def qp_failure_count(time, reports, period):
    # Reports are held over substeps. Count declared control ticks only.
    ticks = np.isclose(time / period, np.round(time / period), atol=1e-9, rtol=0)
    count = 0
    for report, tick in zip(reports[:-1], ticks[:-1], strict=True):
        if report and tick:
            primary = report.get("primary", report)
            count += "qp" in primary and primary["status"] != "solved"
    return count


def pose_angles(rotation):
    """Return pitch and roll in the torso ZYX chart."""
    return (
        np.arctan2(-rotation[2, 0], np.linalg.norm(rotation[:2, 0])),
        np.arctan2(rotation[2, 1], rotation[2, 2]),
    )


def peak_angles(pitch, roll):
    return float(np.max(np.abs(pitch))), float(np.max(np.abs(roll)))
