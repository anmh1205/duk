"""Strict JSON v1 inputs. Paths in validation errors use dotted field names."""

import json
import math
from collections.abc import Callable, Mapping
from copy import deepcopy
from dataclasses import dataclass
from itertools import product
from pathlib import Path
from types import MappingProxyType

from ..simulation.loop import last_control_time


def _fail(path, message):
    raise ValueError(f"{path}: {message}")


def _record(value, path, required, optional=None):
    optional = optional or {}
    if not isinstance(value, dict):
        _fail(path, "expected an object")
    for key in value:
        if key not in required and key not in optional:
            _fail(f"{path}.{key}", "unknown field")
    for key in required:
        if key not in value:
            _fail(f"{path}.{key}", "required field")
    for key, item in value.items():
        (required[key] if key in required else optional[key])(item, f"{path}.{key}")


def _describe(validator, kind, **options):
    validator.form = {"kind": kind, **options}
    return validator


def _object(required, optional=None):
    def validate(value, path):
        _record(value, path, required, optional)

    return _describe(validate, "object", required=required, optional=optional or {})


def _enum(*choices):
    def check(value, path):
        if value not in choices or type(value) is not type(choices[0]):
            _fail(path, f"expected one of {choices}")

    return _describe(check, "enum", choices=choices)


def _number(value, path, *, minimum=None, positive=False, integer=False):
    if (
        type(value) not in ((int,) if integer else (int, float))
        or not math.isfinite(value)
        or (minimum is not None and value < minimum)
        or (positive and value <= 0)
    ):
        qualifier = (
            "positive " if positive else f">= {minimum} " if minimum is not None else ""
        )
        _fail(
            path, f"expected a finite {qualifier}{'integer' if integer else 'number'}"
        )


def _positive(value, path):
    _number(value, path, positive=True)


def _nonnegative(value, path):
    _number(value, path, minimum=0)


def _count(value, path):
    _number(value, path, minimum=1, integer=True)


def _seed(value, path):
    _number(value, path, minimum=0, integer=True)


def _text(value, path):
    if not isinstance(value, str) or not value.strip():
        _fail(path, "expected nonempty text")


def _array(check, size=None, *, minimum=0):
    def validate(value, path):
        if (
            not isinstance(value, list)
            or len(value) < minimum
            or (size is not None and len(value) != size)
        ):
            _fail(
                path,
                f"expected an array with {size if size is not None else f'at least {minimum}'} entries",
            )
        for i, item in enumerate(value):
            check(item, f"{path}[{i}]")

    return _describe(validate, "array", item=check)


def _vector(item, size):
    def check(value, path):
        (_array(item, size) if isinstance(value, list) else item)(value, path)

    return check


def _ordered(value, path):
    _array(_number, 2)(value, path)
    if value[0] >= value[1]:
        _fail(path, "expected strictly increasing limits")


def _unit_interval(value, path):
    _number(value, path, minimum=0)
    if value > 1:
        _fail(path, "expected a number between 0 and 1")


def _table(value, path):
    _array(_number)(value, path)
    if any(left >= right for left, right in zip(value, value[1:])):
        _fail(path, "expected strictly increasing angles")


def _choice_field(key, schemas):
    def check(value, path):
        if type(value) is not dict or key not in value:
            _fail(f"{path}.{key}", "required field")
        _enum(*schemas)(value[key], f"{path}.{key}")
        required, optional = schemas[value[key]]
        _record(value, path, {key: _text, **required}, optional)

    return _describe(check, "choice", key=key, choices=schemas)


_bool = _enum(True, False)
_xyz = _array(_number, 3)
_controller_balance = _object(
    {
        "hip_reference": _number,
        "hip_kp": _nonnegative,
        "hip_kd": _nonnegative,
        "torque_limits": _array(_positive, 4),
        "state_scales": _array(_positive, 4),
        "effort_scale": _positive,
    },
    {"target_speed": _number, "hold_position": _bool, "schedule_angles": _table},
)
_task_kind = {
    "pitch": _number,
    "roll": _number,
    "height": _number,
    "yaw_rate": _number,
    "forward_velocity": _number,
    "hip_posture": _vector(_number, 2),
    "hip_symmetry": _number,
    "regularization": _vector(_number, 10),
}
_task = _choice_field(
    "kind",
    {
        kind: (
            {"reference": check},
            {
                "kp": _nonnegative,
                "kd": _nonnegative,
                "reference_rate": _number,
                "feedforward": _number,
                "weight": _positive,
                "hard": _bool,
            },
        )
        for kind, check in _task_kind.items()
    },
)
_controller_wbc = _object(
    {
        "limits": _object(
            {
                "torque": _array(_positive, 4),
                "hip_position": _ordered,
                "hip_speed": _positive,
                "lookahead": _positive,
                "friction": _array(_nonnegative, 2),
                "minimum_normal": _nonnegative,
            },
            {
                "facets": lambda value, path: _number(
                    value, path, minimum=3, integer=True
                ),
                "gap_gain": _nonnegative,
                "normal_speed_gain": _nonnegative,
            },
        ),
        "levels": _array(_array(_task, minimum=1), minimum=1),
    },
    {
        "solver": _object(
            {},
            {
                "tolerance": _positive,
                "lock_tolerance": _nonnegative,
                "max_iterations": _count,
            },
        ),
        "hierarchical": _bool,
    },
)
_controller = _choice_field(
    "name",
    {
        "constant": ({"settings": _object({"torque": _array(_number, 4)})}, {}),
        "balance_lqr": ({"settings": _controller_balance}, {}),
        "whole_body": ({"settings": _controller_wbc}, {}),
        "supervisor": (
            {
                "settings": _object(
                    {
                        "primary": _controller_wbc,
                        "fallback": _controller_balance,
                        "fallback_after": _count,
                        "recover_after": _count,
                    }
                )
            },
            {},
        ),
    },
)
_estimator_common = {
    "initial_orientation": _xyz,
    "initial_velocity": _xyz,
    "initial_position": _xyz,
    "use_height": _bool,
}
_estimator = _choice_field(
    "name",
    {
        "none": ({}, {}),
        "complementary": (
            {
                "settings": _object(
                    {
                        "tilt_time_constant": _positive,
                        "acceleration_gate": _nonnegative,
                        "slip_threshold": _positive,
                        "velocity_correction": _unit_interval,
                    },
                    _estimator_common,
                )
            },
            {},
        ),
        "ekf": (
            {
                "settings": _object(
                    {
                        "initial_std": _vector(_nonnegative, 12),
                        "gyro_noise": _vector(_nonnegative, 3),
                        "acceleration_noise": _vector(_nonnegative, 3),
                        "gyro_bias_walk": _vector(_nonnegative, 3),
                        "acceleration_bias_walk": _vector(_nonnegative, 3),
                        "wheel_noise": _positive,
                        "slip_threshold": _positive,
                        "dropout_noise_factor": lambda value, path: _number(
                            value, path, minimum=1
                        ),
                    },
                    {
                        **_estimator_common,
                        "initial_gyro_bias": _xyz,
                        "initial_acceleration_bias": _xyz,
                        "contact_gyro_noise": _nonnegative,
                    },
                )
            },
            {"sample_initial_error": _bool},
        ),
    },
)
_sensors = _choice_field(
    "name",
    {
        "none": ({}, {}),
        "truth": ({}, {}),
        "synthetic": (
            {
                "settings": _object(
                    {
                        "imu": _object(
                            {
                                "gyro_noise": _vector(_nonnegative, 3),
                                "acceleration_noise": _vector(_nonnegative, 3),
                                "gyro_bias": _vector(_number, 3),
                                "acceleration_bias": _vector(_number, 3),
                            }
                        ),
                        "encoders": _object(
                            {
                                "position_noise": _vector(_nonnegative, 4),
                                "velocity_noise": _vector(_nonnegative, 4),
                                "position_bias": _vector(_number, 4),
                                "velocity_bias": _vector(_number, 4),
                            }
                        ),
                    },
                    {"contact_force_threshold": _nonnegative},
                )
            },
            {},
        ),
    },
)
_contact_mode = _enum("inactive", "rolling", "sliding")
_wrench = _object({"frame": _text, "wrench": _array(_number, 6)})
_schedule_fields = {
    "plant.friction": _array(_nonnegative, 2),
    "plant.disturbance": lambda value, path: (
        _wrench(value, path) if value is not None else None
    ),
    "plant.contact": _array(_contact_mode, 2),
    "controller.fail_requested": _bool,
    "controller.target_speed": _number,
    "controller.torque": _array(_number, 4),
    "sensors.imu_dropout": _bool,
    "sensors.encoder_dropout": _bool,
    "sensors.injected_wheel_rate": _number,
}


_schedule_schema = _object(
    {"time": _nonnegative, "field": _enum(*_schedule_fields), "value": lambda *_: None}
)


def _schedule(value, path):
    _schedule_schema(value, path)
    _schedule_fields[value["field"]](value["value"], f"{path}.value")


_scenario_schema = _object(
    {
        "schema_version": _enum(1),
        "model": _enum("duk"),
        "formulation": _enum("reduced", "cut_joint"),
        "parameter_path": _text,
        "geometry_path": _text,
        "terrain": _choice_field(
            "name",
            {
                "flat": ({"z0": _number}, {}),
                "step": (
                    {"x_s": _number, "z_left": _number, "z_right": _number},
                    {},
                ),
            },
        ),
        "initial_state": _choice_field(
            "name",
            {
                "stance": (
                    {"hip_angle": _number},
                    {
                        "lean": _number,
                        "height_offset": _number,
                        "preload": _bool,
                        "velocity": _array(_number, 10),
                    },
                ),
                "explicit": (
                    {
                        "q": _array(_number, minimum=11),
                        "v": _array(_number, minimum=10),
                    },
                    {},
                ),
            },
        ),
        "contact": _choice_field(
            "name",
            {
                "rigid": (
                    {"active_set": _array(_contact_mode, 2)},
                    {"tolerance": _nonnegative},
                ),
                "compliant": (
                    {
                        "stiffness": _positive,
                        "damping": _nonnegative,
                        "slip_scale": _positive,
                    },
                    {
                        "normal_law": _enum("linear", "hunt_crossley"),
                        "exponent": _positive,
                    },
                ),
            },
        ),
        "friction": _array(_nonnegative, 2),
        "integrator": _choice_field(
            "name",
            {
                "euler": ({}, {"substeps": _count}),
                "rk4": ({}, {"substeps": _count}),
                "dopri45": (
                    {},
                    {
                        "rtol": _nonnegative,
                        "atol": _positive,
                        "max_step": _positive,
                    },
                ),
            },
        ),
        "control_period": _positive,
        "controller": _controller,
        "estimator": _estimator,
        "sensors": _sensors,
        "duration": _positive,
    },
    {
        "seed": _seed,
        "baumgarte": _array(_nonnegative, 2),
        "initial_command": _array(_number, 4),
        "schedule": _array(_schedule),
        "stop_conditions": _array(
            _choice_field(
                "name",
                {
                    "touchdown": ({"wheel": _enum(0, 1)}, {"terminal": _bool}),
                    "lean": ({"threshold": _positive}, {"terminal": _bool}),
                },
            )
        ),
    },
)


def _check_scenario(data, path):
    _scenario_schema(data, path)
    contact, initial = data["contact"], data["initial_state"]
    ctl, sensors, estimator = (
        data[key]["name"] for key in ("controller", "sensors", "estimator")
    )
    if contact.get("normal_law") == "hunt_crossley" and "exponent" not in contact:
        _fail(f"{path}.contact.exponent", "required for Hunt–Crossley")
    if initial["name"] == "stance":
        if data["terrain"]["name"] != "flat":
            _fail(f"{path}.initial_state.name", "stance requires flat terrain")
        if initial.get("preload") and contact["name"] != "compliant":
            _fail(f"{path}.initial_state.preload", "preload requires compliance")
    else:
        nq, nv = (11, 10) if data["formulation"] == "reduced" else (15, 14)
        _array(_number, nq)(initial["q"], f"{path}.initial_state.q")
        _array(_number, nv)(initial["v"], f"{path}.initial_state.v")
        if not math.isclose(
            sum(x * x for x in initial["q"][3:7]), 1, abs_tol=1e-9, rel_tol=0
        ):
            _fail(f"{path}.initial_state.q", "expected a unit xyzw base quaternion")
    if estimator != "none" and sensors != "synthetic":
        _fail(f"{path}.sensors.name", "the estimator requires synthetic sensor packets")
    if ctl != "constant":
        if data["formulation"] != "reduced":
            _fail(f"{path}.formulation", "feedback controllers require reduced states")
        if sensors != "truth" and estimator == "none":
            _fail(
                f"{path}.controller.name",
                "feedback requires an estimator or explicit truth",
            )
        if ctl in ("balance_lqr", "supervisor") and data["terrain"]["name"] != "flat":
            _fail(f"{path}.terrain.name", "balance LQR requires flat terrain")
    last_tick = last_control_time(data["duration"], data["control_period"])
    for i, entry in enumerate(data.get("schedule", [])):
        field = entry["field"]
        where = f"{path}.schedule[{i}]"
        if entry["time"] > last_tick:
            _fail(f"{where}.time", "no eligible control tick before the run end")
        if (
            (field.startswith("sensors.") and sensors != "synthetic")
            or (field == "controller.target_speed" and ctl != "balance_lqr")
            or (field == "controller.torque" and ctl != "constant")
            or (
                field == "controller.fail_requested"
                and ctl not in ("whole_body", "supervisor")
            )
            or (field == "plant.contact" and contact["name"] != "rigid")
        ):
            _fail(f"{where}.field", "field unavailable for the selected component")


def _freeze(data):
    if isinstance(data, Mapping):
        return MappingProxyType({key: _freeze(value) for key, value in data.items()})
    if isinstance(data, (list, tuple)):
        return tuple(map(_freeze, data))
    return data


def thaw(data):
    if isinstance(data, Mapping):
        return {key: thaw(value) for key, value in data.items()}
    if isinstance(data, tuple):
        return list(map(thaw, data))
    return data


@dataclass(frozen=True, slots=True)
class ScenarioSpec:
    data: Mapping

    @classmethod
    def from_dict(cls, data, *, base_dir=".", path="scenario"):
        _check_scenario(data, path)
        resolved = deepcopy(data)
        for field in ("parameter_path", "geometry_path"):
            resolved[field] = str((Path(base_dir) / data[field]).resolve())
        return cls(_freeze(resolved))

    def prepare_session(self, cancelled):
        # Compose the experiment layer without a dependency from simulation.
        from .runner import prepare_session

        return prepare_session(self, cancelled)

    def to_dict(self):
        return thaw(self.data)


def _assign(spec, field, value, path):
    tokens = field.split(".")
    parent = spec
    for part in tokens[:-1]:
        if type(parent) is dict and part in parent:
            parent = parent[part]
        elif (
            type(parent) is list
            and part.isascii()
            and part.isdecimal()
            and int(part) < len(parent)
        ):
            parent = parent[int(part)]
        else:
            _fail(path, f"unknown scenario field {field!r}")
    leaf = tokens[-1]
    if type(parent) is dict and leaf in parent:
        parent[leaf] = deepcopy(value)
    elif (
        type(parent) is list
        and leaf.isascii()
        and leaf.isdecimal()
        and int(leaf) < len(parent)
    ):
        parent[int(leaf)] = deepcopy(value)
    else:
        _fail(path, f"unknown scenario field {field!r}")


def _refinement(value, path):
    _array(_positive, minimum=3)(value, path)
    if any(not math.isclose(a, 2 * b, rel_tol=1e-12) for a, b in zip(value, value[1:])):
        _fail(path, "expected successive halvings")


def _threshold(value, path):
    _record(value, path, {}, {"min": _number, "max": _number})
    if not value or value.get("min", -math.inf) > value.get("max", math.inf):
        _fail(path, "expected at least one ordered min/max threshold")


_experiment_schema = _object(
    {
        "schema_version": _enum(1),
        "research_question": _text,
        "baseline": _scenario_schema,
        "metrics": _array(_text, minimum=1),
        "acceptance": lambda *_: None,
        "seeds": _array(_seed, minimum=1),
    },
    {
        "variants": _array(
            _object(
                {"name": _text, "overrides": lambda *_: None},
                {"acceptance": lambda *_: None},
            )
        ),
        "sweeps": _array(
            _object({"path": _text, "values": _array(lambda *_: None, minimum=1)})
        ),
        "refinement_steps": _refinement,
        "ensemble_means": lambda *_: None,
        "metric_settings": _object(
            {},
            {
                "lean_threshold": _positive,
                "tracking_target": _number,
                "drive_slip_threshold": _positive,
                "nees_sample_time": _nonnegative,
                "refinement_state_error": _enum("endpoint", "trajectory_max"),
            },
        ),
        "status": _enum("synthetic_research_only"),
    },
)


def form_schema(kind):
    """Describe the validated fields for editors without supplying physical defaults."""

    def expand(validator):
        if validator is _text:
            return {"kind": "text"}
        if validator is _schedule:
            validator = _schedule_schema
        if validator is _refinement:
            validator = _array(_positive, minimum=3)
        descriptor = getattr(validator, "form", {"kind": "value"})
        field_kind = descriptor["kind"]
        if field_kind == "object":
            return {
                "kind": field_kind,
                "fields": {
                    name: {**expand(check), "required": required}
                    for required, section in (
                        (True, descriptor["required"]),
                        (False, descriptor["optional"]),
                    )
                    for name, check in section.items()
                },
            }
        if field_kind == "choice":
            return {
                **descriptor,
                "choices": {
                    name: expand(_object(required, optional))
                    for name, (required, optional) in descriptor["choices"].items()
                },
            }
        if field_kind == "array":
            return {"kind": field_kind, "item": expand(descriptor["item"])}
        return dict(descriptor)

    return expand(
        {"scenario": _scenario_schema, "experiment": _experiment_schema}[kind]
    )


@dataclass(frozen=True, slots=True)
class ExperimentSpec:
    data: Mapping
    baseline: ScenarioSpec
    base_dir: Path

    @classmethod
    def from_dict(
        cls, data, *, base_dir=".", check_cancelled: Callable[[], None] | None = None
    ):
        """Validate the spec. A supplied checkpoint may interrupt sweep validation."""
        root = "experiment"
        _experiment_schema(data, root)
        baseline = ScenarioSpec.from_dict(
            data["baseline"], base_dir=base_dir, path=f"{root}.baseline"
        )
        if "settling_time" in data["metrics"] and "lean_threshold" not in data.get(
            "metric_settings", {}
        ):
            _fail(f"{root}.metric_settings.lean_threshold", "required by settling_time")
        if {"drive_onset_rejection_delay", "drive_slip_updates"}.intersection(
            data["metrics"]
        ) and "drive_slip_threshold" not in data.get("metric_settings", {}):
            _fail(
                f"{root}.metric_settings.drive_slip_threshold",
                "required by drive slip metrics",
            )
        if "nees_at_time" in data["metrics"] and "nees_sample_time" not in data.get(
            "metric_settings", {}
        ):
            _fail(
                f"{root}.metric_settings.nees_sample_time", "required by nees_at_time"
            )
        for field in ("seeds", "metrics"):
            if len(set(data[field])) != len(data[field]):
                _fail(f"{root}.{field}", "duplicate entries")
        ensemble_means = data.get("ensemble_means", {})
        if not isinstance(ensemble_means, dict):
            _fail(f"{root}.ensemble_means", "expected an object")
        for name, source in ensemble_means.items():
            path = f"{root}.ensemble_means.{name}"
            _text(name, path)
            if name in data["metrics"] or source not in data["metrics"]:
                _fail(path, "expected a new metric name and a per-run source metric")
        thresholds = dict.fromkeys((*data["metrics"], *ensemble_means), _threshold)
        _record(
            data["acceptance"],
            f"{root}.acceptance",
            {},
            thresholds,
        )
        names = {"baseline"}
        for i, variant in enumerate(data.get("variants", [])):
            path = f"{root}.variants[{i}]"
            name = variant["name"]
            if (
                name in names
                or "--sweep-" in name
                or "--seed-" in name
                or not all(c.isascii() and (c.isalnum() or c in "-_") for c in name)
            ):
                _fail(f"{path}.name", "expected a unique filename-safe name")
            names.add(name)
            if "acceptance" in variant:
                _record(
                    variant["acceptance"],
                    f"{path}.acceptance",
                    {},
                    thresholds,
                )
            overrides = variant["overrides"]
            if not isinstance(overrides, dict) or not overrides:
                _fail(f"{path}.overrides", "expected a nonempty object of field paths")
            candidate = baseline.to_dict()
            for field, value in overrides.items():
                if field in ("schema_version", "seed"):
                    _fail(f"{path}.overrides.{field}", "reserved experiment field")
                _assign(candidate, field, value, f"{path}.overrides.{field}")
            _check_scenario(candidate, f"{path}.overrides")
        paths = set()
        for i, sweep in enumerate(data.get("sweeps", [])):
            path = f"{root}.sweeps[{i}]"
            field = sweep["path"]
            if field in paths or field in ("schema_version", "seed"):
                _fail(f"{path}.path", "duplicate or reserved sweep field")
            paths.add(field)
            for j, value in enumerate(sweep["values"]):
                candidate = baseline.to_dict()
                _assign(candidate, field, value, f"{path}.path")
                _check_scenario(candidate, f"{path}.values[{j}]")
        spec = cls(_freeze(data), baseline, Path(base_dir).resolve())
        if data.get("sweeps"):
            # Validate combined values before starting a potentially long sweep.
            for _ in spec.cases():
                if check_cancelled is not None:
                    check_cancelled()
        return spec

    def cases(self, *, sweep=True):
        """Resolve baseline, variants and each Cartesian sweep case."""
        yield "baseline", self.baseline
        if not sweep:
            return
        variants = [("baseline", {})] + [
            (item["name"], item["overrides"]) for item in self.data.get("variants", ())
        ]
        sweeps = self.data.get("sweeps", ())
        for name, overrides in variants:
            scenario = self.baseline.to_dict()
            for field, value in overrides.items():
                _assign(
                    scenario, field, thaw(value), f"experiment.cases.{name}.{field}"
                )
            if name != "baseline":
                yield (
                    name,
                    ScenarioSpec.from_dict(
                        scenario,
                        base_dir=self.base_dir,
                        path=f"experiment.cases.{name}",
                    ),
                )
            if sweeps:
                for indices in product(
                    *(range(len(item["values"])) for item in sweeps)
                ):
                    suffix = "_".join(str(index) for index in indices)
                    case_name = f"{name}--sweep-{suffix}"
                    candidate = deepcopy(scenario)
                    path = f"experiment.cases.{case_name}"
                    for item, index in zip(sweeps, indices, strict=True):
                        _assign(
                            candidate,
                            item["path"],
                            thaw(item["values"][index]),
                            f"{path}.{item['path']}",
                        )
                    yield (
                        case_name,
                        ScenarioSpec.from_dict(
                            candidate, base_dir=self.base_dir, path=path
                        ),
                    )

    def acceptance_for(self, case):
        """Resolve base bounds plus any per-metric bounds for the variant."""
        variant_name = case.partition("--sweep-")[0]
        baseline = dict(self.data["acceptance"])
        for variant in self.data.get("variants", ()):
            if variant["name"] == variant_name:
                baseline.update(variant.get("acceptance", {}))
                break
        return baseline


def read_spec_json(path):
    path = Path(path).resolve()

    def unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError(f"{path}: duplicate JSON field {key!r}")
            result[key] = value
        return result

    with path.open(encoding="utf-8") as stream:
        return json.load(stream, object_pairs_hook=unique)


def load_spec(path):
    path = Path(path).resolve()
    data = read_spec_json(path)
    if isinstance(data, dict) and ("baseline" in data or "research_question" in data):
        return ExperimentSpec.from_dict(data, base_dir=path.parent)
    return ScenarioSpec.from_dict(data, base_dir=path.parent)
