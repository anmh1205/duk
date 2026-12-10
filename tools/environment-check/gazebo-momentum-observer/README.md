# Native momentum check, public floating four-bar only

From the repository root, source ROS 2 Jazzy / Gazebo Harmonic, create the
output directory and use a fresh output filename:
```sh
source /opt/ros/jazzy/setup.bash
mkdir -p .local/simulation
python tools/environment-check/gazebo-momentum-observer/run_fixture.py --out .local/simulation/public-floating-momentum.json
```

The runner builds a C++ plugin, starts a paused isolated server, verifies
detach/reattach, free-fall, opposing hinge motions, closed gap, and a bounded
joint command using the unchanged floating fixture and pose observer. The
original floating benchmark remains available without this plugin.

On that *same run*, each unpaused 10 ms sample from 10–400 ms includes
all seven physical links, including the dummy. A read-only PostUpdate
records native mass, world gravity, world COM pose, world central inertia,
COM velocity and angular velocity. PreUpdate only enables velocity checks.
[Gazebo Sim 8.15's Link implementation](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/Link.cc#L259-L275)
specifies its body-local offset overload; link-origin velocity alone is wrong
for a rotating link with an offset inertial center. We separately check
that offset velocity against origin velocity plus omega cross world offset,
and verify each native inertial against the pinned public SDF. Velocities are
never inferred from differences of sparse poses. On the same exact 40 ticks,
the checker compares all seven link origins and attitudes against separate
frame-composed transport Pose_V packets, using 1e-8 m/rad tolerances. A
missing/mismatched pose invalidates the join; only maxima and the pair count
are reported. These two interfaces observe the same simulation, not independent
physical measurements.

In a single world frame calculate P = sum(m v), C = sum(m r)/M,
and H_C = sum(I_world omega + (r − C) × m(v − P/M)). Relative to the first
observed sample, require max norm of ΔP − M g Δt ≤ 0.005 N s (0.33 mm/s
COM drift at 15.1 kg), and max norm of ΔH_C ≤ 0.002 N m s. Both relative
hinge angular speeds must exceed 0.01 rad/s at the final two samples so
frozen angular telemetry cannot pass. These predeclared thresholds are
specific to this numerical fixture, not accuracy estimates or robot limits.
Internal hinge actuation can change kinetic energy; energy is **not**
assumed constant. The report hashes the native record, plugin sources and binary
and states the actual vendor versions. This is neither a launch-time impulse
test nor an independent readback of the solver, applied actuator force,
contact, a wheel-legged robot, or a physical platform.

## Independent world point-velocity gate

On that same run, query [Gazebo's body-local offset overload](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/Link.cc#L259-L275)
at a virtual point (0.2, 0.0, 0.1) m in each link's local frame. This is
not a COM, a wheel or a point on a collision surface. Independently form
its world position **only from** world-composed transport Pose_V, as
`origin_W + R_WL @ offset_L`. Differentiate the world position with the
centered 10 ms and 20 ms half-width stencils; compare
`(4*D10 − D20)/3` directly to the *native* point velocity. In addition,
differentiate `R_WL @ offset_L` alone and compare with native
`v_point − v_origin`. The original momentum calculation still uses only
the native velocities, never the derivative estimate.

Score the 32 center ticks 30–80 ms and 130–380 ms (inclusive, step 10 ms),
on all seven links: 224 vector comparisons. All five samples lie within
the same commanded phase; no endpoint differencing, interpolation, fitted
offset or claim about response exactly at the command transition.
Frozen fixture gates, in m/s: max Euclidean vector discrepancy ≤0.012,
rotation-only discrepancy ≤0.006 and max 10/20 ms stencil disagreement
≤0.002. For orientation, even pure constant gravity under a 1 ms
semi-implicit step yields a 0.004905 m/s velocity vs sampled-position
half-step bias. We do **not** subtract it or assume an unknown solver
error is bounded by stencil agreement. At least one and the same link
must separate its probe and origin velocities by ≥0.05 m/s at both
final scored ticks, rejecting a vacuous zero-rotation agreement.
This checks two interfaces of one public simulation, not physical
accuracy, a generalized wheel Jacobian, ROS delivery, or closed-loop control.

The v2 receipt distinguishes overall acceptance, `momentum_accepted` and
`point_velocity_status`. If momentum fails, the point gate is not evaluated.
A point-only numerical rejection retains the successful momentum verdict.
The SHA-256 of the canonical transport pose witness (sorted JSON keys,
compact separators) and the native JSONL digest identify the inputs;
neither authenticates a publisher.
