# Testing

## Python verification

On Ubuntu, install the Qt runtime libraries used by Python CI.

```bash
sudo apt-get update
sudo apt-get install -y --no-install-recommends libegl1 libxkbcommon0 libgl1 libfontconfig1 libdbus-1-3
```

Run these commands in a Python environment from the repository root.

```bash
python -m pip install -e './robot/software/core[test,dev,research,verification]' -e ./applications/workbench
ruff check .
ruff format --check .
OPENBLAS_NUM_THREADS=1 QT_QPA_PLATFORM=offscreen python -m pytest -q -m 'not ros'
python -m compileall -q robot/software/core/src applications/workbench/src
```

The suite covers the numerical checks, offscreen workbench, ROS description
generation and development configuration tooling. The marker expression
includes tests marked `slow`. See the numerical claims in the
[core reference](../software/core.md#verification).

Both Python CI jobs install `research` for OSQP and SymPy for the planar
oracle. The `verification` matrix job adds Pinocchio, as in the local recipe.
[Python CI workflow](../../.github/workflows/python-core.yml).

## ROS and container verification

The environment workflow builds the images, starts the service, and runs
`colcon build`, the core and workbench tests, an offscreen Qt smoke check, and
the whole-body priority baseline. [Environment workflow](../../.github/workflows/environment.yml).

Run the same verifier in a running development container.

```bash
bash tools/environment-check/verify-dev-container.sh --full
```

The [simulation workflow](../../.github/workflows/simulation.yml) checks the
Gazebo scene, ROS robot description, static TF and advancing simulation clock.
It also launches the cut-loop RViz description headlessly and checks its TF
frames. See the [preview guide](simulation-preview.md) for local launch and
runtime checks.
