# Does an off-centre wheel contact explain the motion of a floating four-bar?

This bench drops a synthetic mechanism in Gazebo. Two contact forces can have
the same linear impulse but act on opposite sides of the system centre of mass.
A test using only vertical momentum could pass both. This experiment checks
the **line of action** as well as the net impulse, and separately asks whether
the mechanism remained closed and actually articulated.

## Experiment

The [fixture generator](fixtures.py) starts from the [public, MIT-licensed
seven-link model](../../../robot/simulation/worlds/public-loop-upstream/).
A solid 0.20 kg cylinder on the lower bar is included in that link's centre
of mass and inertia. There is no wheel-spin joint or motor. The assembly
weighs 15.3 kg and starts with the cylinder 60 mm above the floor top.

| Vary one input | Cases | What it distinguishes |
| --- | --- | --- |
| Internal joints | Passive loop / six rigid joints | Relative hinge motion versus rotation of the entire assembly. Both bases are free to fall. |
| Floor placement | Under the wheel / laterally offset | Contact versus free fall with a live contact observer. |
| Physics step | 1 ms / 0.5 ms | Each trial's discrete impulse balance on its own step grid. |
| XML declaration | Ground first / robot first | Whether the result survives changing declaration order. Not proof of a change to DART's internal body order. |

This gives **16 distinct inputs**, not 16 observations until a named run
actually captures them. Passive and rigid trials need not have equal impulses
or peak forces. The closed mechanism must be attached before the scored
interval; attach/detach transients are not impact evidence.

## Reading the evidence

- **Linear momentum.** Sum mass times the native world velocity **at the
  inertial centre** of each of the seven bodies, not velocity at its link
  origin. Compare the change to gravity plus the measured contact impulse
  from the designated wheel–floor pair. Count each point once. Retain the
  signed three-vector; do not assume a frictionless simulation or replace
  its vertical component with an absolute value. An explicit empty native
  contact list means something different from missing telemetry.
- **Angular momentum.** Use both orbital momentum and each link's spin,
  rotating its full central inertia into world axes. For a fixed world
  reference, include both the gravity moment and the moment of each contact
  force at its reported point. DART [solves the step before integrating the
  positions](https://github.com/dartsim/dart/blob/v6.13.2/dart/simulation/World.cpp);
  use the matching pre-step moment arm, not a nearest-time pose or the new COM.
  For a moving reference retain the exact discrete change of origin:
  `ΔH_C = ΔH_O − (C₀−O)×ΔP − (C₁−C₀)×P₁`. The point-force moment is not a
  separately measured contact torque: the [Gazebo contact
  exporter](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/physics/Physics.cc)
  does not supply one here. The [momentum gate](passive_gate.py) contains
  the frozen thresholds and global sign calibration. Its momentum window is
  (80, 160] ms; velocities at the start are the boundary, not an extra impulse.
- **Loop closure.** The [closure gate](closure_gate.py) compares positions and
  velocities at corresponding joint anchors. Angular velocities may legitimately
  differ across a revolute; a welded pair must retain its relative transform.
  It tests whether the passive near-floor mechanism changes **relative** joint
  angles and rates through impact, rather than merely tilting as a whole.
  Passing total momentum alone cannot show that an internal joint stayed closed.
- **Interpretation.** A pass is same-engine numerical consistency for a named
  public synthetic workload. Do not infer physical peak loads, accuracy against
  hardware, rolling traction, a validated controller or private DUK dynamics.
  This workflow uses the ROS 2 Jazzy simulation image; it does not qualify a
  ROS topic bridge by virtue of running there.

## Capture and replay

The [separate CI job](../../../.github/workflows/public-passive-angular.yml)
runs on a push to the public smoke branch that touches this directory or that
workflow. It checks the active Jazzy/Harmonic Gazebo Sim CLI reports 8.15.0,
runs unit tests in the headless simulation image and invokes
[the runner](run_passive.py) to build the observer and capture each trial.
Keep the previously established [isolated-wheel experiment](../gazebo-impulse-observer/README.md)
separate: its calibration and verdict are not acceptance evidence for this bench.
The target is the stock DART backend (gz-physics 7.9.0, linked DART 6.13.2);
verifying the installed CLI alone does not show which backend a server loaded.

From the root of a **clean public-only checkout** on a supported machine:

```bash
export DEV_UID="$(id -u)" DEV_GID="$(id -g)"
python3 tools/dev/duk-dev.py configure --preset headless
python3 tools/dev/duk-dev.py up

bench=tools/environment-check/gazebo-passive-angular
key=12345-1                    # two positive integers, unique per attempt
rev="$(git rev-parse HEAD)"
out=".local/simulation/public-passive-$key"    # must not already exist
compose=(docker compose -f compose.yaml -f environment/compose/simulation.yaml
         -f .local/simulation/compose.json)
"${compose[@]}" exec -T -e BENCH="$bench" -e RUN_KEY="$key" -e REV="$rev" -e OUT="$out" dev bash -lc '
  set -eo pipefail
  source /opt/ros/jazzy/setup.bash
  python -m pytest -q "$BENCH"
  python "$BENCH/run_passive.py" --run "$OUT" --run-key "$RUN_KEY" --revision "$REV"
'
# After capture and any in-container replay:
python3 tools/dev/duk-dev.py down
```

For a CI result, first check the job's **capture and replay outcomes** plus its
exact commit, run ID and attempt. Extract the attached
`public-passive-angular-RUN_ID-ATTEMPT` artifact to a directory named
`public-passive-RUN_ID-ATTEMPT`. Keep both files as siblings with their
original filenames.
In a complete capture, `public-passive-raw.json.gz` holds the source archive
and `public-passive.json` the derived report. CI replays a copy of the exact
files staged for upload, not the live capture directory. Verify the downloaded bytes:

```bash
(cd /path/to/public-passive-RUN_ID-ATTEMPT && sha256sum --strict --check SHA256SUMS)
```

From the **same revision**, replay the archive without running a Gazebo server.
Use Python with NumPy, SciPy and the Jazzy-vendored Gazebo 10 protobuf bindings
(`gz.msgs10`); the same sourced simulation image is a suitable environment.
Place the extracted artifact where that environment can read it, and replace
the placeholders:

```bash
python tools/environment-check/gazebo-passive-angular/run_passive.py \
  --verify /path/to/public-passive-RUN_ID-ATTEMPT --run-key RUN_ID-ATTEMPT \
  --revision FULL_COMMIT_SHA --expected pass
```

Use `--expected reject` for a rejected capture: it checks whether the rejection
is reproducible without converting it into a pass. Failed capture or replay
may leave a partial artifact for diagnosis. A pre-existing run directory or linked,
empty or oversized evidence file is refused, not archived as fresh. A byte hash identifies that artifact;
it does not prove completeness, dynamics or success. A failure before capture
may have no archive at all.
