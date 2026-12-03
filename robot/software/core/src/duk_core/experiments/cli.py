"""Run, sweep, refine or report a versioned headless benchmark."""

import argparse
import json
from pathlib import Path

from .bundle import RunBundle
from .runner import run_experiment, run_scenario
from .schema import ExperimentSpec, load_spec, thaw


def _report(name, bundle):
    print(f"{name} [{bundle.terminal_reason}]")
    print(f"{'Metric':<30} {'Value':<20} Acceptance")
    for metric, value in bundle.metrics.items():
        rendered = f"{value:.7g}" if type(value) is float else json.dumps(thaw(value))
        verdict = bundle.acceptance.get(metric)
        flag = "" if verdict is None else ("pass" if verdict else "fail")
        if flag:
            flag += (
                f" {json.dumps(thaw(bundle.acceptance_bounds[metric]), sort_keys=True)}"
            )
        print(f"{metric:<30} {rendered:<20} {flag}")


def main(registry, argv=None):
    parser = argparse.ArgumentParser(prog="python -m duk_core.experiments")
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("run", "sweep", "convergence"):
        command = commands.add_parser(name)
        command.add_argument("spec", type=Path)
        command.add_argument("--out", type=Path)
        if name == "convergence":
            command.add_argument("--steps", nargs="+", type=float)
    report = commands.add_parser("report")
    report.add_argument("bundle", type=Path)
    args = parser.parse_args(argv)
    try:
        if args.command == "report":
            path = args.bundle
            runs = (
                [path]
                if (path / "trace.npz").exists()
                else sorted(child.parent for child in path.glob("*/trace.npz"))
            )
            if not runs:
                raise ValueError(f"{path}: no run bundles found")
            for run in runs:
                _report(run.name, RunBundle.load(run))
            return 0
        spec = load_spec(args.spec)
        output = args.out or Path("data/results") / args.spec.stem
        if args.command == "sweep" and not isinstance(spec, ExperimentSpec):
            raise ValueError("sweep requires an experiment spec")
        steps = getattr(args, "steps", None)
        if args.command == "convergence":
            if not steps and isinstance(spec, ExperimentSpec):
                steps = spec.data.get("refinement_steps")
            if not steps or len(steps) < 3:
                raise ValueError("convergence requires at least three step sizes")
        metrics = (
            ("pose_errors", "pose_order", "velocity_errors", "velocity_order")
            if steps
            else ()
        )
        if isinstance(spec, ExperimentSpec):
            passed = True
            for result in run_experiment(
                spec,
                registry=registry,
                sweep=args.command != "run",
                steps=steps,
                additional_metrics=metrics,
            ):
                result.bundle.save(output / result.name)
                _report(result.name, result.bundle)
                passed &= result.passed
            return int(not passed)
        bundle = run_scenario(
            spec, registry=registry, steps=steps or (), metrics=metrics
        )
        bundle.save(output)
        _report(output.name, bundle)
        return int(bundle.terminal_reason == "contact_infeasible")
    except (OSError, ValueError) as exc:
        parser.exit(2, f"{exc}\n")
