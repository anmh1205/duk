# Passive-loop isolation: prespecified public diagnostic, not acceptance

**Question.** On this synthetic, unactuated, offset-floor free-fall fixture, does the
observed numerical departure change with the requested DART constraint solver,
with detaching and reattaching the initial weld, or with removing the weld
system entirely? The design is fixed **after** seeing the historical Dantzig/cycle
failure and **before** seeing the other cells. This is controlled diagnosis, not a
blind replication, parameter search, repair, or qualification of the DUK robot.

## Frozen inputs and comparisons

Source: [public input and runner at the reference revision](https://github.com/anmh1205/duk/tree/a5d7cc02e36e2ac25430b139bee33608e8a7abfa/tools/environment-check/gazebo-passive-angular).
The stock emitter, MIT source/notice and observer source are hash-pinned. The
declared world includes seven free-falling robot links, six regular joints,
one synthetic wheel collision and one offset floor collision (floor center Y =
3 m; ground model inserted first). Keep all poses, inertias, gravity, collision
pairs, ODE collision detection, sensor, stock observer, and source link order.
The public C++ observer stays in the open case too; its weld field must remain
null, not go missing. Use identical runtime image/tool versions per matrix.

At each timestep (500,000 and 1,000,000 ns), run these **five** cases fresh.
Do not carry a Gazebo world or warm solver state between cases.

| Requested solver | Weld intervention | SDF relative to the corresponding archived world |
| --- | --- | --- |
| Dantzig | held | unchanged; no detach/attach commands |
| Dantzig | cycle | unchanged; original detach/attach commands |
| PGS | held | only solver text differs; no commands |
| PGS | cycle | only solver text differs; original commands |
| Dantzig | open | only the DetachableJoint plugin removed; no commands |

The open case is an open-tree **reference**, not a known numerical result.
There is no PGS-open cell at either rate. Even if PGS and Dantzig differ on
every closed run, this matrix cannot show that the difference **depends on
closure**: the corresponding open-tree solver contrast is unmeasured.
Held vs cycle compares the entire command history, not detachment versus
reattachment individually.
The historical archive is not a substitute for either same-run Dantzig/cycle
cell. At 0.5/1 ms, the two baseline SDF SHA-256 values are respectively
`adccb112f5768b66479fea2240704ad2373ff15c3d18045fe86adff0410d94ed`
and `048dd01c4d5e02fca50a2e3b6ed6dc42f0bfe07467143342d35346ae125c4578`;
both match [historical run 48634718019](https://github.com/anmh1205/duk/actions/runs/48634718019),
attempt 1, public ZIP SHA-256 `4424d1fc57073e7b2a8df584aa45d8aec003364ca6b756a89d76ac5645a573b3`.

All arms run to the same intended **240 ms of simulation time**, not wall time.
From a fresh paused world, request batches of **1, 3, 4, N−8** steps (N=480 or
240). Only cycle publishes detach before batch 2 and attach before batch 3.
The two dt arms intentionally retain the stock *step-based* command schedule:
command times differ in seconds. Make within-dt comparisons first; a between-dt
difference is not a pure timestep effect in the cycle cells. Commands/requested SDF
alone cannot prove which weld or solver the native process used. In a cycle,
require old weld ID → null → distinct new ID in the correct batches; allow
asynchronous transition inside the batch, not after its boundary. For held/open
verify one unchanged nonnull native ID / explicit null at each observed step.
Do not require missing open-model command endpoints.

**What is matched, and what is not observed.** The declared tire is 0.04 m
wide with its axis along world Y at rest. The finite floor starts at Y=2 m,
so its initial lateral clearance from the tire is 1.98 m in every cell.
That is not proof of persistent separation after motion; use the actual
contacts and native prefix. The open fixture retains revolute `joint_C`
and the 0.1 kg `dummy_link`, not the detachable weld. Ledger anchors are
the same material landmarks, not a roster of active constraints.
For an already-parented child, the [gz-physics attach
path](https://github.com/gazebosim/gz-physics/blob/9f5b0f5b51c5ad3e8bf9d5081411365a3f983943/dartsim/src/JointFeatures.cc#L550-L596)
uses a [noncolliding mirror and weld constraint, sharing the link's
inertia](https://github.com/gazebosim/gz-physics/blob/9f5b0f5b51c5ad3e8bf9d5081411365a3f983943/dartsim/src/Base.hh#L383-L452).
The observer measures the seven visible links, not the internal mirror.
Their velocities or a weld entity ID do not establish hidden-body momentum,
constraint impulse, or satisfaction of the weld.

## Prespecified reporting

* Report exact SDF SHA, source revision(s), tool and image versions, raw native
  logs/exit status, actual native timestamps/step counts, seven native link
  states, explicit contact arrays and weld ID/transition evidence. A requested
  solver is a configuration; the native startup log identifies the selected
  primary. Neither records per-constraint-group execution: [DART may call a
  secondary solver](https://github.com/dartsim/dart/blob/a51e08c210d7892605c6dc0b9ae96fce4446d9fe/dart/constraint/BoxedLcpConstraintSolver.cpp#L242-L285)
  on a failed primary solve. Do not assign causation or recommend a production
  solver from this diagnostic. Preserve unresolved metadata rather than guessing.
* For complete **and partial** native prefixes report the continuous maximum
  link COM speed departure from ballistic free fall:
  `d(t)=max_i ||v_COM,i^world(t) − (0,0,−9.81)t||₂` (m/s, t in seconds).
  Report the first native tick above 0.01 m/s when present. This descriptive
  threshold predates this matrix; a crossing is neither an “explosion” label
  nor an acceptance threshold. Report maximum and last valid value/time, not
  merely “didn't cross.” A partial prefix must never be padded to 240 ms.
* Distinguish a completed acquisition (all required ticks), an arrested
  acquisition (timeout or external process termination), native process loss
  (observed exit), and invalid/missing evidence (observer/clock/sequence).
  Report whether departure **was observed**, independent of whether capture
  completed. An “exploded” trajectory is a qualitative description only with
  the measured magnitudes and prefix; a signal, absent row, silent endpoint
  or broadphase message alone is not numerical evidence or a DART root cause.
  Mark impossible values/nonfinite rows invalid; retain original native bytes.
  No contact observation is not an observed empty array.
* Do not replace an original failure, loosen an original acceptance bound, or
  select the best arm after observing results. Differences motivate a
  separate confirmatory study; this matrix cannot prove hardware performance,
  contact impulse, R42 closure, or correctness of floating-base control.

## Offline reproduction

In a checkout containing the frozen benchmark, run `python -m pytest -q
tools/environment-check/gazebo-passive-angular/isolation/test_isolation_fixtures.py`.
For separate staging, set `DUK_DIAGNOSTIC_CHECKOUT` to that checkout.
`cases()` returns the ten case records; `build(case, checkout=path)` returns
SDF text and a JSON-safe declared-input ledger. No constructor starts Gazebo.
Optional native SDFormat checks use `gz sdf -k`, or the same `cmdCheck` C ABI
from a trusted SDFormat 14 library explicitly set by `DUK_SDF14_LIB`, with its
schema/dependency paths available. A parse pass is not a native physics run.
