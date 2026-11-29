# DUK Robotics Core

`duk_core` is a ROS-independent Python library for the DUK wheel-legged biped.
It builds one floating-base multibody tree and derives both reduced-coordinate
and cut-joint equations from it.

| Package | Implementation |
| --- | --- |
| [spatial](src/duk_core/spatial/) | SO(3), SE(3), spatial vectors and inertia |
| [multibody](src/duk_core/multibody/) | Joint and tree models, kinematics, dynamics, energy and centroidal momentum |
| [robot](src/duk_core/robot/) | Leg geometry, analytical four-bar kinematics, parameter loading and DUK tree assembly |
| [constraints](src/duk_core/constraints/) | Loop closure, tangent-space reduction, Baumgarte solve and projection |
| [contact](src/duk_core/contact/) | Thin-disk wheel support geometry and material-velocity Jacobians on a horizontal plane |
| [control](src/duk_core/control/) | Zero-order hold, discrete LQR, Bryson weights, finite-horizon Riccati and numerical linearization |

The geometry loader converts the [leg geometry file](../../config/physical/duk_leg_geometry.json)
from millimetres to metres. The complete [parameter fixture](../../../research/experiments/duk-v3/synthetic.json)
is labelled `synthetic_research_only`. The [core reference](../../../docs/software/core.md)
documents the coordinate conventions, equations and verification claims.

## Run the core tests

Run from the repository root with Python 3.12, as in CI.

```bash
python -m pip install -e './robot/software/core[test,verification]'
PYTHONPATH=robot/software/core/src python -m pytest -q robot/software/core/tests
```

The `symbolic` extra enables the independent [planar Lagrangian oracle](tests/oracles/planar_lagrangian.py).
The `verification` extra also enables the [Pinocchio comparison](tests/test_pinocchio_oracle.py).
