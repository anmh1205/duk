"""Executable composition root for runner and post-run metrics."""

from ..metrics.registry import benchmark_registry
from .cli import main

if __name__ == "__main__":
    raise SystemExit(main(benchmark_registry()))
