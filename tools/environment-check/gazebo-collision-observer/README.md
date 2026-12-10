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

## Signed-camber / finite-width control

Add `--camber-out .local/simulation/public-static-wheel-camber.json` to the
runner invocation above. It compiles the plugin once, preserves the original
calibration, and runs three **separate static worlds** in independent partitions.
Each observation contains the collision world poses, cylinder geometry and
plane normal from the same PostUpdate in that world. The compiled Gazebo
Sim version is required to be 8.15.0. These are public synthetic fixtures.

The fixture plane is translated and tilted 30°. Both wheels have radius
0.12 m and centers 0.17 m above that plane; their full axial widths are
0.02 and 0.08 m. At each prescribed axle angle to the plane (−10°, 0°, +10°),
the runner checks the measured pose, axle, normal and dimensions. From those
observations it infers the geometry:
`gap = normal_height - radius * |axis × normal| - half_width * |axis · normal|`.
The first two terms are the thin-disk prediction. A separate oracle rotates
the two end-ring minima in the fixture frame and takes the lower one. At
±10°, the lower end reverses and the wider wheel is about 5.209 mm closer
to the plane. At design zero the full axial interval is equally low, not a
unique rim. The dimension/pose/gap tolerance is 1e−8, and the preregistered
nonzero width contrast must exceed or equal 5 mm. Offline tests independently
transform explicit rim points; they do not observe Gazebo.

Native Gazebo **does not measure distance or contact in this study**. Only
ECM inputs are observed. The two gap estimates, supported end and contrast
are geometric inferences, not DART distances, forces, slipping or touchdown.
A rejected numeric case is retained in the separate report and makes the
runner fail, even when the original calibration succeeded. A failed or timed-out
camber server has no inferred result; the report retains other completed cases.
Failure to start or build the native observer is never a synthetic fallback.
See the [SDFormat cylinder and plane definitions](https://sdformat.org/spec/1.10/geometry/).
