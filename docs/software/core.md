# Floating-base core

The core assembles one DUK open tree and derives reduced and cut-joint dynamics from it. The geometry loader takes the [physical leg geometry](../../robot/config/physical/duk_leg_geometry.json) by explicit path and converts millimetres to metres. The only complete parameter fixture used in verification is [synthetic.json](../../research/experiments/duk-v3/synthetic.json), with status `synthetic_research_only`. See [ADR 0001](../decisions/0001-floating-base-core-rewrite.md) for the adopted design.

## Modules

| Package | Responsibility |
| --- | --- |
| [`spatial`](../../robot/software/core/src/duk_core/spatial) | SO(3) and SE(3) maps, motion and force cross products, spatial inertia |
| [`multibody`](../../robot/software/core/src/duk_core/multibody) | Joint and tree definitions, manifold integration and difference, forward kinematics, frame Jacobians, CRBA, RNEA, ABA, CoM, centroidal momentum and energy |
| [`robot`](../../robot/software/core/src/duk_core/robot) | Geometry and parameter loading, analytic four-bar kinematics, DUK tree assembly and reduced coordinate lift |
| [`constraints`](../../robot/software/core/src/duk_core/constraints) | Loop residuals and acceleration bias, tangent-space reduction, Baumgarte KKT solve and position/velocity projection |
| [`contact`](../../robot/software/core/src/duk_core/contact) | Thin-disk support on horizontal terrain patches, compliant force laws and acceleration-level rigid modes |
| [`dynamics`](../../robot/software/core/src/duk_core/dynamics) | Reduced and cut-joint plants, contact and loop reactions, energy and power, friction-constrained inverse dynamics |
| [`integrators`](../../robot/software/core/src/duk_core/integrators) | Manifold Euler, RK4 and adaptive Dormand–Prince 5(4), event localization and refinement studies |
| [`reduced`](../../robot/software/core/src/duk_core/reduced) | Symmetric sagittal restriction and the fixed-hip wheeled inverted pendulum |
| [`control`](../../robot/software/core/src/duk_core/control) | Linear control numerics, fixed-hip balance and full reduced whole-body QP/HQP |
| [`estimation`](../../robot/software/core/src/duk_core/estimation) | Complementary attitude and odometry filter, floating-base error-state EKF |
| [`simulation`](../../robot/software/core/src/duk_core/simulation) | Sampled control, explicit observation sources, synthetic sensors and typed traces |
| [`experiments`](../../robot/software/core/src/duk_core/experiments) | Versioned JSON specs, component composition, sequential runner, bundles and CLI |
| [`metrics`](../../robot/software/core/src/duk_core/metrics) | Mechanics, control, estimator and refinement summaries |

The multibody algorithms use the spatial-vector recursions in [Featherstone, *Rigid Body Dynamics Algorithms* (2008)](https://link.springer.com/book/10.1007/978-1-4899-7560-7).

The architecture test enforces the package dependencies. The core uses the
standard library and NumPy. Inverse dynamics and control also use SciPy.
Whole-body QP/HQP uses OSQP 0.6 through the optional `research` extra.

## Frames and velocities

World axes are +x forward, +y left and +z up. At nominal orientation, torso axes align with world axes. The canonical leg coordinates `(x_c, y_c)` map to torso `(x, z)`, so canonical positive CCW rotation uses axis `−y`. Both legs use the same planar geometry. The left and right mount offsets come from their respective entries in `spatial.lateral_mounts_m`.

A rigid transform stores the child pose in its parent frame and maps a child point to `R x + p`. The free-flyer configuration stores the torso origin in world coordinates and its unit quaternion in `xyzw` order. Motion vectors use `[linear; angular]` order, with the base twist expressed in torso axes. Force vectors use `[force; torque]` order. RNEA and ABA take external wrenches about the body origins in body axes. Gravity is a world acceleration, and joint damping contributes to the generalized bias.

Forward kinematics returns local spatial accelerations and provides local classical accelerations by adding `ω × v_linear` to the linear term. Frame Jacobian references match Pinocchio. `local` uses the named frame origin and axes, `world` uses the world origin and axes, and `local_world_aligned` uses the named origin and world axes. The frame classical bias gives `J̇v` in the last reference.

## Tree and cut joints

The free flyer carries the torso. On each side the tree has branches `torso → AB → BCO → wheel` and `torso → CD`. The joints are at A, B, O and D, respectively. The two copies of C are fixed frames on BCO and CD. Each loop residual takes the x and z components of their world displacement transformed back into torso axes. Differentiating in the moving torso axes defines `G` and `γ = −Ġv`, including off the constraint surface.

Let `q` be the canonical linkage angle, `θ_DA` the fixed D→A direction, `β(q)` the B→C angle and `δ(q)` the D→C angle. Angles are torso-relative and canonical CCW. The passive angles use the continuous branch obtained from the B→D direction and the signed angle to the respective link.

| Joint | Zero placement rotation and positive axis | Full tree coordinate |
| --- | --- | --- |
| A, actuated | `θ_DA` about `−y`, then joint rotation about `+y` | `q_A = q`, so `θ_AB = θ_DA − q` |
| B, passive | Aligned with AB at B, axis `−y` | `q_B = β(q) − θ_AB` |
| D, passive | Aligned with the torso at D, axis `−y` | `q_D = δ(q)` |
| O, actuated | Aligned with BCO at O, axis `−y` | `ψ`, the wheel angle relative to BCO |

Each moving link uses its origin at the incoming joint and its x and z axes along the link's `(u, n)` basis. The CoM and principal moments come from the planar and spatial parameter sections. Wheels have concentric CoMs and axisymmetric inertias. Actuation columns follow hip L, hip R, wheel L, wheel R.

## Reduced and cut-joint equations

The reduced configuration is `y = (p, R, q_L, q_R, ψ_L, ψ_R)`, with `R` stored as the same `xyzw` quaternion as in the full tree. The lift `Φ(y)` uses the offset map above. Its velocity map `v = T(y)ẏ` copies the six local base components and the hip and relative spin rates. For each hip column, the B and D rows are `β′(q) + 1` and `δ′(q)`. The only nonzero entries of `Ṫẏ` are those passive rows, with values `β″(q) q̇²` and `δ″(q) q̇²`.

The reduced equations use `M_r = Tᵀ M T`, `h_r = Tᵀ(h + M Ṫẏ)` and `S_r = Tᵀ S`. The cut-joint equations use `M a + h = S τ + Gᵀ λ` with `G a = γ − 2α Gv − β²g`. Optional projection corrects the position in tangent increments and removes the velocity component normal to the constraint surface.

## Wheel contact and plant outputs

The thin-disk geometry assumes a locally horizontal plane. `FlatTerrain` uses
a constant height and `StepTerrain` chooses between two horizontal patches
according to the world x coordinate of the support point, with the right patch
selected at the edge. The edge is a height discontinuity. The wheel geometry
evaluates the lowest point of the disk, with gap positive above the patch. The
right-handed contact frame is ordered longitudinal, lateral, normal. Its
heading is the normalized cross product of world +z with the positive axle
direction. The material velocity is `J v` at the support point. The contact
bias `J̇ v` includes motion of the support point on the disk and rotation of
the contact axes.

`CompliantContact` clips the normal force at zero. Its linear law uses
`k δ + b δ̇` and the Hunt–Crossley option uses `k δ^p (1 + c δ̇)`. Penetration
`δ = max(−gap, 0)` gives the elastic potential `k δ^(p+1)/(p+1)`, with
`p = 1` for the linear spring. Tangential force is isotropic regularized
Coulomb friction with magnitude `μ N tanh(‖v_t‖/s)`, directed against slip.
The law reports dissipated power after normal-force clipping. Energy balance
holds within a horizontal patch.

The scenario supplies the left/right friction coefficients. A scheduled
`plant.friction` assignment replaces those coefficients at its control tick.
Legacy `mu_L` and `mu_R` entries in physical parameter fixtures are optional.
Numeric entries remain available to readers of the legacy planar data.
They have no effect on plant friction.

`RigidContact` takes declared modes in left/right order. Rolling fixes all
three contact acceleration components. Sliding fixes the normal acceleration
and applies Coulomb friction along the negative slip direction. With positive
friction the sliding direction requires nonzero slip. The cut-joint solver
includes the loop acceleration rows in the same system. Redundant rows can
give nonunique reactions. When the least-squares split fails a cone check,
the solver searches the reaction null space by projection before accepting
or rejecting the split. The report includes the ranks, equation residuals,
normal margins and circular-cone margins. Sustained contact starts from
compatible positions and velocities. The caller declares mode changes,
and impact handling is outside this phase.

`DukPlant` exposes accelerations, gaps, tangential slip, contact forces, power
and energy in either formulation. Its manifold methods delegate to the
corresponding configuration representation. `to_full` lifts reduced states
to tree states. A world-axis external wrench is applied about the named frame
origin. Cut-joint output contains the C-pin multipliers in torso x/z axes and
the loop residual. On the closure surface the multiplier gives the force on
BCO at C, with its opposite on CD. Inverse dynamics fits actuator and reaction
forces subject to circular Coulomb cones. Static equilibrium places the CoM
above a common axle on flat ground and solves for hip torques with zero wheel
torque.

The acceleration solve skips inactive rigid wheels and computes their
gaps and slip only on access. At a vertical axle the inactive disk has no
unique support point or heading. The trace sets `contact_geometry_valid`
false for that wheel, with zeros in its gap and slip slots. Contact metrics
exclude unavailable samples. Active wheel dynamics still require defined
contact geometry.

## Integration and sampled simulation

Semi-implicit Euler advances the rates before applying the configuration
increment. RK4 and Dormand–Prince 5(4) use a recentered exponential chart
with the inverse right differential for the floating base. The adaptive scheme
compares configurations with the plant's manifold difference and rates
componentwise, with absolute and relative tolerances. It returns the accepted
step length and the next proposal. All schemes hold the command across stages
and adaptive retries.

If a rigid-contact stage or endpoint is infeasible, the integrator raises
`InfeasibleContactStep` with the failing evaluation time and feasibility
report. The sampled loop terminates with `contact_infeasible` and discards
the proposed step. The `contact_feasibility` channel records the report at
each sampled rigid state. A terminal event records the failed report at
its evaluation time, attached to the last recorded state. A command that
fails at a control tick terminates at that tick. For these runs the runner
records requested metrics as undefined and every acceptance bound fails.
A failed refinement run terminates its study and retains the failed trace.

Scalar events, including gap crossings and lean thresholds, are bracketed
at accepted step endpoints and localized by bisection with the held command.
A step can miss crossings that leave both endpoints on the same side.
Refinement studies report errors against the finest run for pose, velocity,
energy, event time and peak slip. Use `refinement_state_error: trajectory_max`
to compare the pose and rate histories on the nested sample grid. The default
compares endpoints. A reported order requires two consecutive positive
adjacent log-ratios within 0.5 of each other, before the finest reference
ratio. An RK4 stability check can also report the maximum amplification
of damped modes of the initial held-command linearization for each step.
An unstable step suppresses the study order.

The sampled loop holds each controller command from its tick to the next
tick or termination. Scheduled assignments apply before sensing at the first
control tick at or after the requested time. The trace records both times.
Scenario validation rejects requests whose first eligible tick would be at
or after the run end. Live edits also require an unprocessed eligible tick.
Sensor models take caller-supplied parameters and explicit seeds. They report
torso angular rate and specific force in torso axes, and hip and relative
wheel-spin encoder readings in joint coordinates. Observations contain
measurements and any estimator output. A `TruthObserver` explicitly exposes
state and marks the observation source as `truth` in the trace.

A trace stores time-aligned named channels with units, frames and temporal
semantics. `sampled_state` represents a sample at its timestamp,
`held_command` applies from that timestamp, `interval_mean` describes the
preceding interval, and `event` carries discrete records with their own
timestamps. Traces support JSON-safe dictionaries and compressed NPZ files.

## Reduced views

The sagittal restriction uses torso x, torso z, canonical CCW pitch, common
hip angle and common absolute CCW wheel spin. It projects mass, bias and
actuation and exposes normal and longitudinal rolling rows for both wheels.
The fixed-hip pendulum further constrains the wheel heights and spins by
flat-ground rolling. It central-differences the projected nonlinear plant
about upright in `[axle x, axle velocity, lean, lean rate]`, using translation
symmetry for the cyclic axle-position derivative. Lean is zero when the
upper CoM is directly above the axle and positive forward. Input is the sum
of forward wheel torques, applied equally with sign reversed in the tree's
CCW convention. The closed-form oracle uses wheel mass and spin inertia,
upper mass and CoM distance, and pitch inertia about the axle, aggregated
from the same tree.

## Balance and whole-body control

`BalanceLQR` discretizes the pendulum model at the mean observed hip angle.
The optional gain table clamps at its endpoints and interpolates within them.
Position hold stores the axle midpoint in world coordinates at the first
valid observation and projects its relative displacement onto the current
heading. The other balance states are heading-projected axle velocity, torso
pitch relative to the WIP upright, and pitch rate. Static inverse dynamics supplies
the hip feedforward torque at the reference posture. Hip PD and wheel LQR
commands are clipped to the declared actuator limits, with requested and
applied torques in the report.

`WholeBodyController` takes a reduced state and a rolling belief per wheel.
Task rows use world-aligned frame kinematics and the reduced-coordinate lift.
Pitch and roll use the torso ZYX chart. Height uses the torso origin, yaw
rate uses world vertical angular velocity, and forward speed is the torso
velocity along its horizontal heading. Other tasks track hip posture and
symmetry or regularize acceleration. Each task specifies its reference,
feedback, weight and optional hard equality.

The QP decision vector contains reduced acceleration, four actuator torques
and two contact-frame forces. It enforces the reduced equations, rolling
contact acceleration on flagged wheels, zero force on the others, a minimum
normal force, and torque and hip travel/rate bounds. The friction polygon is
inscribed in the Coulomb cone, with facet count set in the solver input
(four in the supplied benchmarks). Hip bounds enforce the full constant-
acceleration lookahead, including interior extrema. Normal gap and speed
stabilization are optional. An active contact in this QP is modeled as rolling
even when the controlled plant uses compliance.

Weighted mode optimizes the acceleration tasks together. Hierarchical mode
solves each priority with OSQP and locks the unweighted attained components
of higher levels by equality or within a declared box. Each nonzero level
objective is normalized. The solver checks primal feasibility, stationarity
and dual complementarity before locking its output. The report records
solver statuses, elapsed time, task residuals and post-solve violations.
A failed whole-body solve emits an explicit status and a zero
standalone command. The supervisor holds the last successful command during
brief failures and switches to LQR after the configured failure count. It
keeps evaluating WBC during fallback and returns after the configured count
of consecutive successes.

## Estimation and observations

The sensor packets contain torso gyro and specific force, joint position
and rate, and optional binary contact switches. In the synthetic sensor
model the switches use a declared threshold on simulated normal force.
The sampled synthetic IMU also sends the preceding interval's angular
increment and specific-force impulse as rates in midpoint torso axes, with
the declared sample noise and bias. The EKF uses this interval sample to
propagate across the command held during that interval. Instantaneous
samples still describe the tick and keep their existing timestamp semantics.
The complementary filter integrates gyro and acceleration, corrects roll
and pitch with the gravity direction under a specific-force magnitude gate,
and corrects velocity using the wheel contact-point residual when rolling
is plausible.

The EKF uses a right-multiplicative SO(3) attitude error, world velocity,
and body-frame gyro and accelerometer biases. The 12-dimensional covariance
is propagated with the IMU and bias noise. The wheel update uses the encoder
and gyro rates with the same disk-support Jacobians as the plant. It treats
zero material-point velocity as a pseudo-measurement. Its slip gate uses
the smaller of the configured threshold and three wheel-noise standard
deviations. Accepted residual tangential velocity adds uncertainty along
its direction in the contact measurement covariance. The correction uses
body axes, the Joseph covariance update and a tangent-space reset. During
IMU dropout the EKF extrapolates the last available IMU input with increased
process uncertainty. Missing encoders suppress the rolling update and the
reduced state output.

Absolute yaw and horizontal position require an external reference. The
reported horizontal position is dead reckoning from a declared origin and
has no covariance state. Optional height is recovered algebraically from
accepted contacts and the specified terrain height. A static test can
separate vertical accelerometer bias from gravity more readily than it can
separate horizontal bias from tilt. Both filters consume sensor packets only.
A truth-driven scenario must explicitly choose the `truth` observation
source, which the trace records. Truth used by offline error metrics is read
from the recorded plant trace.

An EKF scenario can set `estimator.sample_initial_error` to draw the initial
error from its declared diagonal prior, `initial_std`. The draw offsets the
configured initial attitude on SO(3) and the configured velocity and bias
means additively. The synthetic IMU, encoders and initial-error draw use
independent random streams derived from the run seed. In the drive-slip case
the initial means describe the synthetic stance at rest, including the
declared IMU bias means. The test models a noisy standstill initialization
with the declared wheel velocity noise as the initial velocity standard
deviation on each axis. The synthetic IMU biases are constant and the
drive-slip scenario sets their process random walks to zero.

## Headless experiments and metrics

A version 1 scenario declares the model and formulation, input-file paths,
terrain, initial state, contact law, integration and control settings,
observations, duration and optional scheduled changes and events. The loader
resolves relative paths against the input file. A version 1
experiment adds the research question, baseline, variants, Cartesian
field sweeps, seeds, metric names and acceptance bounds. A variant may
add or replace per-metric bounds for its cases. Scheduled fields
apply at control ticks and the trace records requested and effective times.
Touchdown and lean events are localized on bracketed integration steps.

From the repository root, install the `research` extra for the WBC benchmarks.

```bash
PYTHONPATH=robot/software/core/src python -m duk_core.experiments run research/benchmarks/dynamics/free_flight_conservation.json
PYTHONPATH=robot/software/core/src python -m duk_core.experiments sweep research/benchmarks/balancing/lean_recovery_lqr_vs_wbc.json
PYTHONPATH=robot/software/core/src python -m duk_core.experiments convergence research/benchmarks/contact/rolling_refinement.json
PYTHONPATH=robot/software/core/src python -m duk_core.experiments report data/results/rolling_refinement
```

`run` evaluates the baseline for the declared seeds. `sweep` also evaluates
variants and sweep combinations. `convergence` evaluates fixed steps against
the finest run and preserves that run's trace when integration completes.
Version 2 bundles contain `spec.json`, `provenance.json`, `trace.npz`,
`metrics.json`, `evaluation.json`, and the hashed files under `inputs/`.
Provenance records the available git revision and dirty status, input hashes,
the loaded fixture's parameter status, package versions, platform and seed.
`evaluation.json` stores resolved metric settings, the case's acceptance
bounds and per-metric verdicts. The CLI `report` command displays the saved
verdicts and bounds.

`RunBundle.load(directory)` verifies the embedded inputs against their recorded
hashes. Use `bundle.rebuild_plant()` for model inspection or
`bundle.resolved_spec` to run the scenario using the embedded files.
`bundle.resolved_input_paths` exposes those verified paths. The original
resolved scenario remains available as `bundle.spec` for inspection. Legacy
four-file bundles can still open their recorded results when the scenario
passes current validation. They need the original inputs for model rebuild.
CLI output defaults to
`data/results/<spec name>/`. Bundle directories must be new or empty.

Mechanics metrics summarize energy drift, loop closure, contact force
extrema, penetration and peak slip. Control metrics include lean settling
time, peak lean and roll, effort, tracking error, saturation, QP failures
and fallback time. RMS integrates squared signals on the actual sample
grid, using held commands and piecewise-linear state errors. Estimator
metrics include SO(3) orientation and world velocity RMSE and tangent-space
NEES. A singular covariance at any sampled estimate makes the NEES summary
undefined for that sample set. Per-run mean and peak NEES describe the
recorded time series. The drive-slip benchmark uses `nees_at_time` at 0.15 s
and takes its mean across seeds through `ensemble_means`. Each run bundle
records the checkpoint, seeds, per-run score, ensemble score and applicable
verdict. The [verification protocol](../research/verification-protocol.md)
defines the two-sided interval. The drive-slip measures use the recorded
torque-change time, contact forces and slip to check the first rejection
and count slipping contacts that still received rolling updates.

## Verification

Run the suite from the repository root with the optional `test`, `verification` and `research` extras for the oracles and QP tests.

```bash
python -m pip install -e './robot/software/core[test,verification,research]'
PYTHONPATH=robot/software/core/src python -m pytest -q robot/software/core/tests
```

| Test | Claim checked |
| --- | --- |
| [Spatial](../../robot/software/core/tests/test_spatial.py) | SO(3)/SE(3) round trips through π, Jacobian differentials and inverses, motion/force duality, inertia transforms, and rejection of invalid inertias. |
| [Multibody](../../robot/software/core/tests/test_multibody.py) | Newton–Euler and closed-form double-pendulum agreement, positive-definite symmetric mass matrices, ABA/RNEA and mass/bias identities, finite-difference frame/CoM kinematics and gravity, the Christoffel identity, and energy and momentum drift below `1e-6` over a 2 s unforced floating-chain RK4 run. |
| [Pinocchio oracle](../../robot/software/core/tests/test_pinocchio_oracle.py) | Open-tree mass, nonlinear effects, forward dynamics, CoM, centroidal momentum, frame placements and Jacobians agree at eight seeded configurations to `1e-9` relative tolerance with a small absolute floor. |
| [Four-bar](../../robot/software/core/tests/test_fourbar.py) | Rigid lengths, assembly sides, FK/IK round trips, finite-difference point and angle derivatives, signed right-side limits and tangency rejection by inverse kinematics. |
| [DUK tree and planar oracle](../../robot/software/core/tests/test_duk_tree.py) | Canonical placements, closure and `GT = 0` to `1e-12`, analytic lift derivatives, off-manifold loop derivatives, position and velocity projection, multiplier sign, and agreement with the [copied symbolic planar model](../../robot/software/core/tests/oracles/planar_lagrangian.py). |
| [Cut-joint trajectory](../../robot/software/core/tests/test_cut_joint_dae.py) | Free-flying cut-joint and reduced trajectories start from the same closed state and run unforced with gravity for 0.5 s at a 5 ms RK4 step. With and without Baumgarte gains, sampled maximum loop drift is below `1e-8 m` and maximum joint angle difference is below `1e-7 rad`. |
| [Wheel support](../../robot/software/core/tests/test_wheel_contact.py) | Tilted disk support, gap, frame, finite-difference Jacobian bias and the vertical-axle singularity. |
| [Contact and plant](../../robot/software/core/tests/test_contact_phase2a.py) | Step patch selection and contact-frame velocity and bias, unilateral and isotropic force laws, lossless and damped drop energy, flat static stance in both formulations, sliding and inverse cone limits, named-frame disturbance power, driven rolling, and a 0.3 s comparison of wheel and torso poses and passive CD moments. Parameters are synthetic. |
| [Integration, events and convergence](../../robot/software/core/tests/test_integrators.py) | Free-flight orders near one and four for Euler and RK4, adaptive embedded error and endpoint agreement, touchdown localization with fixed and adaptive methods, and scalar refinement metrics. |
| [Sampled simulation](../../robot/software/core/tests/test_sampled_loop.py) | Command hold within ticks for fixed and adaptive runs, schedule timing, JSON and NPZ round trips, explicit truth labelling, seeded sensor observations, terminal events and cut-joint loop residuals. |
| [SimulationSession](../../robot/software/core/tests/test_simulation_session.py) | Stepped and batch equivalence, paused edits and their effective tick, rejection when no edit tick remains, and cancellation at the last completed tick. |
| [Reduced views](../../robot/software/core/tests/test_reduced_views.py) | Symmetric sagittal mass, bias, actuation, gaps and rolling rows against the planar Lagrangian oracle. The numerical and closed-form WIP linearizations agree at two synthetic hip angles and each upright has one positive pole and rank-four controllability. |
| [Control numerics](../../robot/software/core/tests/test_control_numerics.py) | Zero-order hold, Riccati solutions, finite differences, weight validation and rejection of unstabilizable plants or unstable closed loops. |
| [Phase 2b control](../../robot/software/core/tests/test_phase2b_control.py) | Static inverse-dynamics torque agreement, active friction limits, weighted versus strict priority, hard-task infeasibility, finite-difference task bias, supervisor transitions, and compliant lean recovery with truth-labelled observations. |
| [Phase 2b estimation](../../robot/software/core/tests/test_phase2b_estimation.py) | Two-sided static ensemble NEES at a fixed time, gyro and vertical accelerometer bias convergence, yaw covariance growth through dropout, and rejection of encoder-injected and drive-induced slip. |
| [Phase 2b experiments](../../robot/software/core/tests/test_phase2b_experiments.py) | Validation of all seven specs, end-to-end free-flight and formulation agreement runs, portable bundle round trips, and time-weighted metrics on a nonuniform grid. |
| [Core audit regressions](../../robot/software/core/tests/test_core_audit_regressions.py) | Infeasible lift-off, rigid reaction splitting, vertical-axle free flight, local RK4 stability and asymptotic order, scaled HQP and solver failure, translated position hold, dynamic NEES and slip timing, singular covariance, schedule validation, friction ownership and relocatable acceptance evidence. Runs the checked-in touchdown and rolling specs against their bounds. The rolling sweep is marked `slow`. |
| [Layer dependencies](../../robot/software/core/tests/test_architecture.py) | Each package uses only its declared dependencies. The executable composes the runner and metrics registry. The library runner receives metrics through its registry. |

The sagittal oracle uses `η = (x, z, θ, q_L, q_R, φ_L, φ_R)`. The comparison sets the base position to `(x, 0, z)`, uses rotation `θ` about `−y`, and samples configurations at equal left and right hip angles. The lift still includes independent hip columns and wheel columns. The oracle uses absolute CCW spin, so `ψ_i = φ_i − θ − β(q_i)` and `ψ̇_i = φ̇_i − θ̇ − β′(q_i) q̇_i`. The base translation rate maps to torso axes with `Rᵀ`, and the angular rate maps to `(0, −θ̇, 0)`. The test projects mass, gravity, bias and actuation into these seven coordinates and includes the time derivative of the sagittal velocity lift in the bias comparison.
