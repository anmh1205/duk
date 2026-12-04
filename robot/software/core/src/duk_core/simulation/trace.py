"""Time-aligned typed channels and portable trace serialization."""

import json
from collections.abc import Mapping
from copy import deepcopy
from dataclasses import asdict, dataclass, is_dataclass, replace
from os import PathLike
from types import MappingProxyType
from typing import Literal

import numpy as np

Semantics = Literal["sampled_state", "held_command", "interval_mean", "event"]
_SEMANTICS = ("sampled_state", "held_command", "interval_mean", "event")


def json_value(value):
    """Convert NumPy values and ordinary containers to strict JSON values."""

    def convert(item):
        if isinstance(item, np.ndarray):
            return item.tolist()
        if isinstance(item, np.generic):
            return item.item()
        if is_dataclass(item) and not isinstance(item, type):
            return asdict(item)
        raise TypeError(f"Cannot serialize {type(item).__name__} as trace data")

    return json.loads(json.dumps(value, default=convert, allow_nan=False))


@dataclass(frozen=True, slots=True)
class Channel:
    """Values indexed by trace time, with unit, frame and temporal semantics."""

    values: np.ndarray
    unit: str
    frame: str
    semantics: Semantics


class Trace:
    """Append complete samples, then freeze to time-aligned arrays.

    A held command at time t applies on the interval starting at t. An
    interval mean at t describes the preceding interval. Event samples are
    JSON payloads (typically a list or null) and may carry their own times.
    """

    def __init__(
        self, channels: Mapping[str, tuple[str, str, Semantics]], *, metadata=None
    ):
        if any(kind not in _SEMANTICS for _, _, kind in channels.values()):
            raise ValueError("Unknown channel semantics")
        self._spec = dict(channels)
        self._metadata = json_value(metadata or {})
        self._times: list[float] = []
        self._rows: dict[str, list] = {name: [] for name in channels}
        self._channels: Mapping[str, Channel] | None = None

    @property
    def metadata(self) -> dict:
        return json_value(self._metadata)

    @property
    def terminal_reason(self) -> str | None:
        return self._metadata.get("terminal_reason")

    @property
    def time(self) -> np.ndarray:
        time = np.asarray(self._times, dtype=float)
        time.setflags(write=False)
        return time

    @property
    def channels(self) -> Mapping[str, Channel]:
        if self._channels is not None:
            return MappingProxyType(
                {
                    name: replace(channel, values=deepcopy(channel.values))
                    if channel.semantics == "event"
                    else channel
                    for name, channel in self._channels.items()
                }
            )
        return MappingProxyType(
            {name: self._channel(name, rows) for name, rows in self._rows.items()}
        )

    def _channel(self, name, rows):
        unit, frame, kind = self._spec[name]
        if kind == "event":
            values = np.empty(len(rows), dtype=object)
            values[:] = json_value(rows)
        else:
            values = np.asarray(rows)
        values.setflags(write=False)
        return Channel(values, unit, frame, kind)

    def append(self, time: float, **samples) -> None:
        if self._channels is not None:
            raise RuntimeError("Trace is frozen")
        if not np.isfinite(time) or (self._times and time <= self._times[-1]):
            raise ValueError("Trace times must be finite and strictly increasing")
        if samples.keys() != self._rows.keys():
            raise ValueError(
                "A trace sample must contain exactly the declared channels"
            )
        normalized = {}
        for name, value in samples.items():
            if self._spec[name][2] == "event":
                normalized[name] = json_value(value)
            else:
                array = np.array(value)
                previous = self._rows[name]
                if (
                    array.dtype.kind not in "biuf"
                    or not np.isfinite(array).all()
                    or (previous and previous[0].shape != array.shape)
                ):
                    raise ValueError(
                        f"Expected finite numeric samples of fixed shape for {name}"
                    )
                normalized[name] = array
        self._times.append(float(time))
        for name, value in normalized.items():
            self._rows[name].append(value)

    def append_event(self, channel: str, event) -> None:
        """Attach a discrete event to the last sample without adding a state."""
        if self._channels is not None:
            raise RuntimeError("Trace is frozen")
        if self._spec[channel][2] != "event" or not self._times:
            raise ValueError("Expected a recorded event channel")
        self._rows[channel][-1].append(json_value(event))

    def freeze(self, *, terminal_reason: str | None = None) -> "Trace":
        if self._channels is None:
            self._channels = self.channels
            self._rows.clear()
            if terminal_reason is not None:
                self._metadata["terminal_reason"] = terminal_reason
        return self

    def snapshot(self) -> "Trace":
        if self._channels is not None:
            return self
        result = Trace(self._spec, metadata=self._metadata)
        result._times = self._times.copy()
        result._channels = self.channels
        result._rows.clear()
        return result

    def to_dict(self) -> dict:
        return {
            "time": self.time.tolist(),
            "metadata": self.metadata,
            "channels": {
                name: {
                    "unit": channel.unit,
                    "frame": channel.frame,
                    "semantics": channel.semantics,
                    "values": json_value(channel.values),
                }
                for name, channel in self.channels.items()
            },
        }

    @classmethod
    def from_dict(cls, data: dict) -> "Trace":
        channels = data["channels"]
        specs = {
            name: (entry["unit"], entry["frame"], entry["semantics"])
            for name, entry in channels.items()
        }
        result = cls(specs, metadata=data.get("metadata"))
        times = data["time"]
        if any(len(entry["values"]) != len(times) for entry in channels.values()):
            raise ValueError("Trace channel and time lengths differ")
        for i, timestamp in enumerate(times):
            result.append(
                timestamp,
                **{name: entry["values"][i] for name, entry in channels.items()},
            )
        return result.freeze()

    def save(self, path: str | PathLike) -> None:
        """Save numeric arrays directly and event payloads as JSON, without pickle."""
        manifest = {"metadata": self.metadata, "channels": {}}
        arrays = {"time": self.time}
        for i, (name, channel) in enumerate(self.channels.items()):
            key = f"channel_{i}"
            manifest["channels"][name] = {
                "key": key,
                "unit": channel.unit,
                "frame": channel.frame,
                "semantics": channel.semantics,
            }
            arrays[key] = (
                np.array(
                    [json.dumps(value, allow_nan=False) for value in channel.values],
                    dtype=str,
                )
                if channel.semantics == "event"
                else channel.values
            )
        arrays["manifest"] = np.array(json.dumps(manifest, allow_nan=False))
        with open(path, "wb") as stream:
            np.savez_compressed(stream, **arrays)

    @classmethod
    def load(cls, path: str | PathLike) -> "Trace":
        with np.load(path, allow_pickle=False) as archive:
            data = json.loads(archive["manifest"].item())
            data["time"] = archive["time"].tolist()
            for entry in data["channels"].values():
                values = archive[entry.pop("key")]
                entry["values"] = (
                    [json.loads(value) for value in values]
                    if entry["semantics"] == "event"
                    else values
                )
        return cls.from_dict(data)
