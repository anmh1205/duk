# Development Environment

## Contract

DUK uses one containerized development environment with two supported front ends:

1. VS Code Dev Containers;
2. Docker Compose CLI.

Both consume the same `compose.yaml` service and the same Dockerfile. Editor lifecycle hooks must not be required to install project dependencies.

## Image composition

The development Dockerfile is `environment/docker/ros/Dockerfile`.

The base image is the official ROS `${ROS_DISTRO}-ros-base` image. The official ROS image owns the ROS/Ubuntu pairing for the selected distro. DUK adds only project-specific development requirements.

The image installs the core's `test`, `research` and `verification` extras and the workbench dependencies into `/opt/duk-venv`. These include pytest, OSQP, Pinocchio, SymPy, PySide6 and pyqtgraph. The image also installs the shared libraries required for offscreen Qt. NumPy is constrained to `>=1.26,<2` for ROS distributions whose apt-provided binary Python extensions may still target the NumPy 1.x ABI.

The image build resolves dependencies from each project's package metadata and README using temporary package scaffolds. At runtime the bind-mounted workspace supplies both packages through the following setting.

```text
PYTHONPATH=/workspace/robot/software/core/src:/workspace/applications/workbench/src
```

This separates dependency-image rebuilds from ordinary source editing:

```text
pyproject/development image change -> rebuild image
ordinary Python source change       -> immediately visible
```

## User and file ownership

The image runs as the non-root `duk` account. Its default build UID/GID is `1000:1000`, matching the normal first-user identity on Ubuntu workstations.

Dev Containers declare `remoteUser=duk` and enable Linux UID/GID remapping. Compose CLI users whose host identity is not `1000:1000` can override `DEV_UID` and `DEV_GID` through a local `.env` before rebuilding the image.

The developer account has passwordless sudo for interactive development tasks. Persistent tool/dependency changes still belong in the Dockerfile rather than in manual container state.

## Persistent and ephemeral state

The source repository is bind-mounted at `/workspace`. ROS build artifacts are intentionally kept outside that source tree. The image sets `COLCON_DEFAULTS_FILE=/etc/duk-colcon-defaults.yaml`, so a normal `colcon build` writes to `/opt/duk-ros` without adding build/install/log directories to the repository.

ROS workspace output is separated into named volumes:

- `ros-build`;
- `ros-install`;
- `ros-log`.

The named volumes are mounted at `/opt/duk-ros/build`, `/opt/duk-ros/install` and `/opt/duk-ros/log`. The Compose project name is `duk-${ROS_DISTRO}`, so these volumes are distro-specific.

Container-local manual package changes are ephemeral and should not be relied upon.

## ROS shell environment

Interactive Bash shells source the selected ROS installation and source the DUK ROS overlay when `/opt/duk-ros/install/setup.bash` exists.

The core numerical package remains ROS-independent.

## Environment verification

`tools/environment-check/verify-dev-container.sh` checks:

- the selected ROS installation;
- the DUK virtual environment;
- required developer commands;
- NumPy, SciPy and SymPy availability;
- that `duk_core` resolves from the mounted workspace rather than a stale image copy.

Full mode checks installed dependencies, builds the ROS workspace with `colcon build`, imports OSQP and Pinocchio, and starts a Qt application offscreen. It runs the core and workbench test suites and checks the whole-body priority baseline against its declared acceptance bounds. [Whole-body priority benchmark](../../research/benchmarks/balancing/whole_body_priority.json).

The `Development environment` GitHub Actions workflow builds and exercises the Compose environment for the ROS distributions declared by that workflow.

## Deliberately separate future concerns

The opt-in [VMware simulation preview](simulation-preview.md) supplies an explicit
Jazzy desktop extension and a static two-leg geometry smoke test. Its graphics
settings are not inherited by the base environment.

GPU/NVIDIA runtime configuration, Jetson/JetPack images, GUI forwarding, direct USB/CAN access and ROS 2 communication with external physical networks are not implicit in the base image. Add them as explicit platform or Compose extensions when their requirements are established.


## Dev Container Buildx compatibility

Buildx 0.37.2 started enforcing filesystem read entitlements for Compose/Bake. Older Docker Compose releases did not grant read access to a Dockerfile located outside the build context. Dev Container CLI creates a temporary `Dockerfile-with-features` outside the repository context, so that combination can fail before the DUK Dockerfile itself is evaluated.

Docker Compose **5.7.0**, released on 2 November 2026, includes the upstream permission fix. Use Compose 5.7.0 or newer when possible.

DUK CI checks the installed Compose version. It enables `BUILDX_BAKE_ENTITLEMENTS_FS=0` only when the runner is older than 5.7.0; newer Compose versions run without the override. Normal Compose matrix jobs never use this compatibility flag.

If a local workstation cannot yet update Compose and hits the `Dockerfile-with-features` filesystem-entitlement error, a bounded temporary workaround is:

```bash
BUILDX_BAKE_ENTITLEMENTS_FS=0 code .
```

This disables Buildx filesystem entitlement checking for builds started by that process, so do not persist it globally. Remove it after upgrading Docker Compose.
