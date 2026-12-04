"""Portable run directories. Deserialization never unpickles trace data."""

import hashlib
import json
import platform
import subprocess
from dataclasses import dataclass, field
from importlib import metadata
from pathlib import Path
from tempfile import TemporaryDirectory

from ..simulation.trace import Trace
from .schema import ScenarioSpec, _freeze, thaw

_INPUTS = ("parameter", "geometry")
_BUNDLE_VERSION = 2


def read_inputs(spec):
    inputs = {}
    for name in _INPUTS:
        try:
            inputs[name] = Path(spec.data[f"{name}_path"]).read_bytes()
        except OSError as exc:
            raise ValueError(f"scenario.{name}_path: {exc}") from exc
    return inputs


def hashes_for(inputs):
    return {
        f"{name}_sha256": hashlib.sha256(content).hexdigest()
        for name, content in inputs.items()
    }


def input_hashes(spec):
    return hashes_for(read_inputs(spec))


def _verify(inputs, recorded):
    for name, digest in hashes_for(inputs).items():
        if digest != recorded.get(name):
            raise ValueError(f"Run bundle input does not match {name}")


def provenance(spec, *, hashes):
    def git(directory, *args):
        try:
            result = subprocess.run(
                ["git", "-C", str(directory), *args],
                check=True,
                capture_output=True,
                text=True,
                timeout=5,
            )
        except (OSError, subprocess.SubprocessError):
            return None
        return result.stdout.strip()

    versions = {}
    for package in ("duk-core", "numpy", "scipy", "osqp"):
        try:
            versions[package] = metadata.version(package)
        except metadata.PackageNotFoundError:
            versions[package] = None
    directory = Path(__file__).resolve().parent
    commit = git(directory, "rev-parse", "HEAD")
    if commit is None:
        directory = Path.cwd()
        commit = git(directory, "rev-parse", "HEAD")
    status = git(directory, "status", "--porcelain") if commit is not None else None
    return {
        "git_commit": commit,
        "git_dirty": bool(status) if status is not None else None,
        "packages": versions,
        "python": platform.python_version(),
        "platform": platform.platform(),
        "seed": spec.data.get("seed", 0),
        **hashes,
    }


@dataclass(frozen=True, slots=True)
class RunBundle:
    spec: ScenarioSpec
    provenance: dict
    trace: Trace
    metrics: dict
    metric_settings: dict = field(default_factory=dict)
    acceptance_bounds: dict = field(default_factory=dict)
    acceptance: dict = field(default_factory=dict)
    _inputs: dict = field(default_factory=dict, repr=False, compare=False)
    _directory: Path | None = field(default=None, repr=False, compare=False)

    @property
    def resolved_input_paths(self):
        """Verified filesystem paths for model inspection or another run."""
        if self._directory is None:
            paths = {
                f"{name}_path": Path(self.spec.data[f"{name}_path"]) for name in _INPUTS
            }
        else:
            paths = {
                f"{name}_path": self._directory / "inputs" / f"{name}.json"
                for name in _INPUTS
            }
        _verify(
            {name: paths[f"{name}_path"].read_bytes() for name in _INPUTS},
            self.provenance,
        )
        return paths

    @property
    def resolved_spec(self):
        data = self.spec.to_dict()
        data.update({key: str(path) for key, path in self.resolved_input_paths.items()})
        return ScenarioSpec.from_dict(data)

    def rebuild_plant(self, registry=None):
        """Rebuild the plant using hash-verified inputs from this bundle."""
        from .runner import build_plant

        return build_plant(self.resolved_spec, registry)

    @property
    def terminal_reason(self):
        return self.trace.terminal_reason

    @property
    def events(self):
        channels = self.trace.channels
        return tuple(
            sorted(
                (
                    event
                    for channel in ("events", "schedule")
                    for row in channels[channel].values
                    for event in row
                ),
                key=lambda event: event.get("time", event.get("effective_time")),
            )
        )

    def save(self, directory):
        directory = Path(directory).resolve()
        source = Path(__file__).resolve().parents[2]
        if source.name == "src" and (
            source == directory or source in directory.parents
        ):
            raise ValueError("Run bundles must be written outside src")
        directory.parent.mkdir(parents=True, exist_ok=True)
        if directory.exists() and (not directory.is_dir() or any(directory.iterdir())):
            raise FileExistsError(
                f"Run bundle destination already contains files: {directory}"
            )
        with TemporaryDirectory(
            dir=directory.parent, prefix=f".{directory.name}-"
        ) as temporary:
            staging = Path(temporary)
            inputs = self._inputs or read_inputs(self.spec)
            _verify(inputs, self.provenance)
            (staging / "inputs").mkdir()
            for name in _INPUTS:
                (staging / "inputs" / f"{name}.json").write_bytes(inputs[name])
            for name, data in (
                ("spec", self.spec.to_dict()),
                ("provenance", self.provenance),
                ("metrics", self.metrics),
                (
                    "evaluation",
                    {
                        "schema_version": _BUNDLE_VERSION,
                        "metric_settings": self.metric_settings,
                        "acceptance_bounds": self.acceptance_bounds,
                        "acceptance": self.acceptance,
                    },
                ),
            ):
                (staging / f"{name}.json").write_text(
                    json.dumps(thaw(data), indent=2, allow_nan=False, sort_keys=True)
                    + "\n",
                    encoding="utf-8",
                )
            self.trace.save(staging / "trace.npz")
            staging.replace(directory)

    @classmethod
    def load(cls, directory):
        directory = Path(directory).resolve()

        def read(name):
            return json.loads((directory / f"{name}.json").read_text(encoding="utf-8"))

        spec = ScenarioSpec.from_dict(read("spec"), base_dir=directory)
        origin = _freeze(read("provenance"))
        trace = Trace.load(directory / "trace.npz")
        results = _freeze(read("metrics"))
        if not (directory / "evaluation.json").exists():
            return cls(spec, origin, trace, results)
        evaluation = read("evaluation")
        if evaluation["schema_version"] != _BUNDLE_VERSION:
            raise ValueError("Unsupported run bundle schema version")
        inputs = {
            name: (directory / "inputs" / f"{name}.json").read_bytes()
            for name in _INPUTS
        }
        _verify(inputs, origin)
        return cls(
            spec,
            origin,
            trace,
            results,
            _freeze(evaluation["metric_settings"]),
            _freeze(evaluation["acceptance_bounds"]),
            _freeze(evaluation["acceptance"]),
            _freeze(inputs),
            directory,
        )
