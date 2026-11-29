"""Portable run directories. Deserialization never unpickles trace data."""

import hashlib
import json
import platform
import subprocess
from dataclasses import dataclass
from importlib import metadata
from pathlib import Path
from tempfile import TemporaryDirectory

from ..simulation.trace import Trace
from .schema import ScenarioSpec, _freeze, thaw


def input_hashes(spec):
    hashes = {}
    for field in ("parameter", "geometry"):
        try:
            content = Path(spec.data[f"{field}_path"]).read_bytes()
        except OSError as exc:
            raise ValueError(f"scenario.{field}_path: {exc}") from exc
        hashes[f"{field}_sha256"] = hashlib.sha256(content).hexdigest()
    return hashes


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
            for name, data in (
                ("spec", self.spec.to_dict()),
                ("provenance", self.provenance),
                ("metrics", self.metrics),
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
        directory = Path(directory)

        def read(name):
            return json.loads((directory / f"{name}.json").read_text(encoding="utf-8"))

        return cls(
            ScenarioSpec.from_dict(read("spec"), base_dir=directory),
            _freeze(read("provenance")),
            Trace.load(directory / "trace.npz"),
            _freeze(read("metrics")),
        )
