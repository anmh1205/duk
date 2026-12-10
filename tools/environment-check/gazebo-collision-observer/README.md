# Gazebo Harmonic collision observation: public calibration bench

In the DUK simulation image, from the repository root:

```sh
. /opt/ros/jazzy/setup.bash
python -m pytest -q tools/environment-check/gazebo-collision-observer/test_fixture.py
python3 tools/environment-check/gazebo-collision-observer/run_fixture.py \
  --out .local/simulation/gazebo-public-collision-observation.json
```

The runner builds the C++ plugin, then starts three isolated five-iteration
headless servers. A single positive unpaused PostUpdate must report three
distinct, fully scoped collision entities at one simulated time. The public
SDF uses translated and rotated cylinder/plane collisions, including a
deliberately different left visual and a same-name collision under the wrong link. World positions, orientations, wheel
axes, cylinder dimensions and an oblique ground normal are checked against
closed-form answers. The sphere and renamed-collision negative controls must
each produce their specific rejection without a valid observation. Use a new
output path for a new run; old evidence is not overwritten. The report includes
SHA-256 digests of the frozen build/world inputs, runner, compiled Linux plugin,
and each mutated control world.

**Limit:** this observes the geometry in Gazebo Sim’s entity-component
manager, not the physics engine’s private collision shapes, forces or a
contact patch. The fixtures are static, not a model of the DUK robot. Offline
tests exercise parser, validation and coordinate arithmetic, not the server.

Primary references: [system plugin lifecycle and build](https://gazebosim.org/api/sim/8/createsystemplugins.html),
[creation of collision entities](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/SdfEntityCreator.cc),
[world-pose composition](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/Util.cc).
