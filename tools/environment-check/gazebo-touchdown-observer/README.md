# Public dynamic wheel touchdown control

This is one freely falling synthetic cylinder and one stationary finite box in
Gazebo Harmonic 8.15.0. It tests **when the engine first reports their contact
pair**, separately from when stock transport delivers that same positive
measurement. It does not determine continuous time of impact, validate force or
normal sign, establish rolling/contact accuracy on a robot, or use robot drawings.

## Run and inspect

In the stock project Jazzy **simulation** image, source the ROS underlay
(`source /opt/ros/jazzy/setup.bash`). From a clean checkout, choose new output
paths in an existing directory:

```sh
python -m pytest -q tools/environment-check/gazebo-touchdown-observer/
python tools/environment-check/gazebo-touchdown-observer/run_fixture.py \
  --out .local/simulation/public-touchdown.json \
  --raw-out .local/simulation/public-touchdown-raw.json.gz
```

A nonzero exit is a rejection, even if several worlds passed. The JSON summary
lists each case, its exact world hash, compile inputs, plugin hash, accepted
event samples or reason for rejection. The raw archive contains the
generated SDF, native log and discovery checks for each attempted world.
The summary names and hashes the compressed archive. Extract the raw logs with
`gzip -cd .local/simulation/public-touchdown-raw.json.gz` (JSON). CI retains
both files as the **public-native-touchdown-evidence** artifact after checking
their case inventory, generated worlds and raw digest and replaying every
accepted case from its captured streams. Outputs are collected in a new directory
specific to the workflow attempt; a stale previous report is never published. The tests that
use fabricated streams exercise the scorer and are not native observations.

## Registered world and evidence

- A 1 kg uniform cylinder starts still, centered at world z = 0.17 m. Its
  radius is 0.12 m; the positive cylinder axis (local collision Z) is inclined
  +10° to the horizontal. Full widths are 20 and 80 mm. Inertia is recomputed
  for each width; this is not a mass-property fit to a real wheel.
- Gravity is (0,0,−9.81) m/s². The horizontal top of the 2 × 2 × 0.1 m
  ground box is at z = 0. Both widths run at 1 ms and 0.5 ms to 120 ms.
  At **each** step size, an additional 80 mm cylinder drops beside a box
  offset by +3 m in x: the wheel crosses the z=0 reference **surface with
  its rim**, but there is no support geometry beneath it. Each fresh world
  explicitly requests DART, ODE collision detection and the Dantzig solver;
  the verbose log must show the loaded DART engine. Requested detector/solver
  settings are not an independent readback of their internal state.
- From rest at fixed attitude the ideal geometric crossing is about 101.05 ms
  for 20 mm and 95.65 ms for 80 mm. These are only preregistered ballistic
  consistency references. The decision uses observed adjacent physics-step
  tags and only orders the widths when those event intervals are disjoint.
  The gate also checks approach velocity, post-onset deviation from free fall,
  fine/coarse consistency, and geometry of the negative control.
- Each server starts paused in a unique partition. Both sensor routes need a
  single typed publisher/subscriber before the run and after drain (discovery,
  not authentication). One request advances a fixed number of steps; no
  interpolation, resampling, wall-clock alignment or nearest-tick matching.
- Native PostUpdate rows distinguish a missing ContactSensorData from a
  present but empty one on the named wheel collision. The latter is meaningful
  only with same-engine positive controls. The recorder also subscribes to
  independent **delivery paths**: the wheel model's typed Pose_V and the
  stock Contacts topic. These channels share a simulation; they are not an
  independent physical ground truth. Silence on Contacts is never a negative.

[Harmonic Contact sensor publisher](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/contact/Contact.cc#L133-L152) /
[physics contact-component population](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/physics/Physics.cc#L3920-L4051) /
[Gazebo Sim 8 physics selection](https://gazebosim.org/api/sim/8/physics.html).
