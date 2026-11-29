# ADR 0001 — Rebuild the core around one floating-base multibody model

- **Status:** Adopted (2026-11-28, repository owner)
- **Scope:** `robot/software/core`, `applications/operator-dashboard`,
  `robot/software/ros2_ws/src/duk_description` consumers of the core
- **Purpose:** the repository is the platform for a master's thesis on a
  simulation-and-verification platform for the DUK wheel-legged biped. Its core is
  floating-base dynamics with closed-chain legs and rolling contact. Whole-body
  control, balance control and state estimation are built on top of it.

## Context

The previous core grew around six study notebooks (NB1–NB6). Each study introduced
its own model view: a symbolic seven-coordinate planar biped, a lambdified numeric
evaluator, a wheeled inverted pendulum, a prescribed-hip rolling reduction and a 3D
"lift" of the planar model (`SpatialBiped`). The 3D model assembled `M` and `h` by
hand from planar body Jacobians, so the floating-base model depended on the planar
one, not the reverse. State, effort and contact-force conventions differed between
views. Simulation runners, sensor synthesis and controller policies were split
between the core and the dashboard, and the dashboard branched on NB labels.

An architecture audit (2026-11-28) concluded that no single canonical
floating-base model existed, the four-bar closure had only one treatment, NB6
results depended on the integration step without a convergence check, and the
UI organization did not match the research questions.

## Decisions

1. **In-house multibody dynamics, independent oracle.** The core implements a
   general spatial-vector multibody library (Featherstone formulation: forward
   kinematics, frame Jacobians, CRBA, RNEA, ABA, centroidal momentum, energy) on a
   kinematic tree with a free-flyer root. Pinocchio is used only in tests as an
   independent oracle. The former symbolic planar Lagrangian model is kept as a
   second independent oracle under `robot/software/core/tests/oracles/`, not as a
   package API.
2. **Both four-bar treatments, compared.** The DUK tree cuts each four-bar at
   joint C. Two formulations are derived from the same tree:
   - *Reduced:* one coordinate per leg (`q_hip`) with `q_full = Φ(y)`,
     `v_full = T(y) ẏ`; the reduced equations are `TᵀMT ÿ + Tᵀ(h + M Ṫ ẏ) = TᵀBu`.
     This is the primary plant.
   - *Cut-joint DAE:* the open tree plus loop constraints `g(q) = 0` solved with
     Lagrange multipliers, Baumgarte stabilization and optional projection. It is
     used as a reference, to recover pin reaction forces and to measure drift.
3. **Qt is the only interactive UI.** The browser dashboard is removed. Every
   experiment also runs headless from a CLI against the same experiment schema.
4. **Tear down and rebuild.** The NB1–NB6 structure, the planar/spatial model
   family, the NB runners and the NB-specific dashboard are deleted rather than
   migrated behind compatibility adapters. Verified mathematics (the closed-form
   four-bar solver and its derivatives, discrete LQR numerics) is ported into the
   new modules with its tests. The repository may be partially red between
   rebuild phases on the working branch; `main` only receives green states.

## Target core layout

```text
duk_core/
  spatial/       SO(3)/SE(3) maps, spatial motion/force algebra, spatial inertia
  multibody/     Joint types, Model/Data, FK, Jacobians, CRBA, RNEA, ABA, energy,
                 centroidal momentum (robot-agnostic)
  robot/         DUK description: leg geometry, closed-form four-bar solver,
                 parameter sets with provenance, tree builder, coordinate maps
  constraints/   Loop-closure constraints, coordinate reduction, stabilization
  contact/       Wheel–ground geometry, contact Jacobians, force laws, rigid solve
  dynamics/      Forward/inverse dynamics of the constrained, contacting robot
  integrators/   Lie-group integration on SE(3) × Rⁿ, fixed/adaptive schemes,
                 events, convergence utilities
  reduced/       Derived views (sagittal projection, wheeled inverted pendulum),
                 each obtained from the full model with stated assumptions
  control/       LQR/MPC numerics, linearization, whole-body QP/HQP, balance
  estimation/    Sensor models, filters, floating-base estimator
  simulation/    Plant protocol, sampled-control loop, faults, traces
  experiments/   Scenario/experiment schema, registry, runner, run bundles
  metrics/       Mechanics, control, estimation and convergence metrics
  visualization/ Plotting and animation of run bundles
```

Dependency direction: `spatial → multibody → robot/constraints/contact → dynamics
→ integrators → reduced/control/estimation → simulation → experiments → metrics`.
Lower layers never import higher ones; the architecture test enforces it.

## Conventions

- SI units inside the core. Millimetres appear only in the geometry file loader.
- World frame: `+x` forward, `+y` left, `+z` up. Body frame of the torso uses the
  same axes at the nominal pose. The canonical leg plane `(x_c, y_c)` maps to body
  `(x, z)`; a counter-clockwise canonical rotation is a rotation about body `−y`.
- Free-flyer configuration `q = (p_WB, R_WB, q_joints)`; velocity
  `v = (v_B, ω_B, q̇_joints)` with base linear and angular velocity expressed in the
  **body** frame (local), matching the spatial-algebra convention. Conversions to
  world-frame quantities are explicit functions.
- `M(q) v̇ + h(q, v) = S τ + Σ J_cᵀ f_c (+ J_loopᵀ λ)`, where `h` contains Coriolis,
  centrifugal, gravity and joint damping terms.

## Parameters

Physical values are never chosen in code. A `ParameterSet` carries a provenance
status (`identified`, `measured`, `cad`, `synthetic_research_only`). The existing
synthetic fixture remains the only complete set and every result produced from it
is labelled synthetic.

## Consequences

- Earlier notebooks, NB runners and dashboard records are not readable after the
  rebuild. Results are regenerated from the new experiment schema.
- The thesis claims are verification claims on synthetic parameters plus
  cross-model and cross-engine agreement until identified parameters exist.
- Open decisions that remain with the owner: contact law used for the primary
  benchmarks beyond the compliant baseline, the rigid hybrid impact model, the
  sensor suite for the floating-base estimator and the external dynamic engine
  used for full-robot comparison.
