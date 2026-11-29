# Testing

## Python verification

From the repository root:

```bash
python -m pip install -e './robot/software/core[test,dev,verification]'
ruff check .
ruff format --check .
PYTHONPATH=robot/software/core/src python -m pytest -q -m 'not ros'
python -m compileall -q robot/software/core/src
```

The suite covers the floating-base mechanics, generic LQR, ROS description
generation and development configuration tooling. The
[core reference](../software/core.md#verification) lists the numerical claims.
The [Python CI workflow](../../.github/workflows/python-core.yml) installs
`symbolic` for the planar oracle and also runs with `verification` to exercise
Pinocchio.

## ROS and container verification

The [environment workflow](../../.github/workflows/environment.yml) builds the
images, starts the service, checks the development toolchain and mounted source,
and runs `colcon build` and the core tests. In a running development container:

```bash
bash tools/environment-check/verify-dev-container.sh --full
```

The [simulation workflow](../../.github/workflows/simulation.yml) checks the
Gazebo scene, ROS robot description, static TF and advancing simulation clock.
It also launches the cut-loop RViz description headlessly and checks its TF
frames. See the [preview guide](simulation-preview.md) for local launch and
runtime checks.
