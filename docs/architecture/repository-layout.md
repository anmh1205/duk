# Repository Layout

This document defines the agreed directory ownership of the DUK monorepo. It is a **folder and artifact-placement reference**, not a robot system design, a list of adopted algorithms, or a statement that the described subsystems are operational.

## Project tree

```text
duk/
├── README.md                           # Repository entry and navigation
├── AGENTS.md                           # Root agent-instruction framework
├── CONTRIBUTING.md                     # Contribution documentation (reserved)
├── LICENSE                             # Repository license
├── compose.yaml                        # Existing Compose entry point
├── .env.example                        # Example environment variables
├── .gitignore                          # Git exclusions
├── .dockerignore                       # Docker build-context exclusions
├── .editorconfig                       # Editor settings
├── .devcontainer/                      # Development-container configuration
│   └── devcontainer.json
├── .github/                            # GitHub collaboration and CI
│   ├── workflows/                      # Workflow definitions
│   └── ISSUE_TEMPLATE/                 # Issue templates
│
├── robot/                              # Robot-specific engineering assets
│   ├── README.md
│   ├── AGENTS.md
│   ├── hardware/
│   │   ├── mechanical/                 # Mechanical engineering
│   │   │   ├── cad/
│   │   │   │   ├── assemblies/         # Editable assembly sources
│   │   │   │   └── parts/              # Editable part sources
│   │   │   ├── drawings/               # Engineering drawings
│   │   │   └── manufacturing/          # Fabrication exports
│   │   └── electronics/                # Electrical and electronic engineering
│   │       ├── boards/                 # Board design projects
│   │       ├── system/
│   │       │   ├── power/              # System power design
│   │       │   └── wiring/             # System wiring design
│   │       └── libraries/              # Shared electronic design libraries
│   ├── software/
│   │   ├── core/                       # ROS-independent Python robotics library
│   │   │   ├── README.md
│   │   │   ├── pyproject.toml          # Python package configuration
│   │   │   ├── src/duk_core/
│   │   │   │   ├── spatial/            # Spatial algebra and inertia
│   │   │   │   ├── multibody/          # Robot-independent tree algorithms
│   │   │   │   ├── robot/              # DUK geometry, parameters and tree
│   │   │   │   ├── constraints/        # Four-bar closure and reduction
│   │   │   │   ├── contact/            # Wheel support geometry
│   │   │   │   └── control/            # Generic LQR numerics
│   │   │   └── tests/                  # Core package tests
│   │   │       └── oracles/            # Independent symbolic planar model
│   │   ├── ros2_ws/
│   │   │   └── src/                    # ROS 2 package locations
│   │   │       ├── duk_description/    # Static robot descriptions and RViz
│   │   │       ├── duk_interfaces/     # Reserved ROS interfaces
│   │   │       ├── duk_control/        # Reserved ROS control integration
│   │   │       ├── duk_estimation/     # Reserved state estimation
│   │   │       ├── duk_hardware/       # Reserved hardware interface
│   │   │       ├── duk_gazebo/         # Static Gazebo preview
│   │   │       └── duk_bringup/        # Reserved ROS bringup
│   │   └── firmware/                   # Embedded software
│   ├── simulation/
│   │   ├── worlds/                     # Simulation environments
│   │   └── scenarios/                  # Reserved for the experiment schema
│   └── config/
│       ├── physical/                   # Physical robot parameters
│       ├── controllers/                # Controller configuration
│       └── calibration/                # Calibration records
│
├── research/
│   ├── README.md
│   ├── AGENTS.md
│   ├── experiments/                    # Reproducible scientific studies
│   ├── benchmarks/
│   │   ├── balancing/                  # Balance evaluation
│   │   └── trajectory-tracking/        # Trajectory evaluation
│   └── publications/                   # Scientific manuscripts
│
├── applications/
│   ├── README.md
│   ├── workbench/                      # Qt experiment and verification interface
│   │   ├── src/duk_workbench/           # Workbench package
│   │   └── tests/                      # Offscreen Qt tests
│   ├── gateway/                        # External connectivity
│   └── mobile/                         # Mobile application
│
├── environment/
│   ├── README.md
│   ├── AGENTS.md
│   ├── docker/
│   │   ├── ros/                        # Existing ROS image definition
│   │   ├── research/                   # Reserved research environment
│   │   ├── applications/               # Reserved application image area
│   │   └── jetson/                     # Reserved Jetson image area
│   ├── compose/                        # Compose extensions
│   ├── platforms/                      # Platform declarations
│   └── dependencies/                   # Environment dependencies
│
├── scripts/                            # Ad hoc developer scripts
├── tools/                              # Maintained engineering utilities
│   ├── model-generation/
│   ├── validation/
│   ├── dev/                            # Local simulation environment CLI
│   └── environment-check/
├── tests/                              # Cross-component verification
│   ├── integration/
│   ├── compatibility/
│   └── system/
├── data/                               # Local records and generated results
│   ├── recordings/
│   ├── results/
│   └── generated/
└── docs/                               # Full engineering documentation scope
```

Git preserves intentional empty directories using `.gitkeep`. The tree omits those marker files and individual implementation files unless their names clarify a structural boundary.

## Documentation tree

The documentation hierarchy reserves the full project scope. Populated pages
describe established work, including the Python core layers and development
checks. Other technical pages remain placeholders until their topics are decided.

```text
docs/
├── README.md                           # Documentation index
├── architecture/
│   ├── README.md                       # Architecture navigation
│   ├── repository-layout.md            # Established folder architecture
│   ├── overview.md                     # Reserved: system architecture
│   ├── runtime-architecture.md         # Reserved: runtime architecture
│   ├── data-contracts.md               # Reserved: cross-component data contracts
│   ├── parameter-governance.md         # Reserved: parameter lifecycle
│   └── engineering-workflows.md        # Reserved: cross-discipline workflows
├── hardware/
│   ├── README.md                       # Hardware navigation
│   ├── mechanical.md                   # Reserved: mechanical engineering
│   ├── electronics.md                  # Reserved: electronics engineering
│   ├── manufacturing.md                # Reserved: fabrication
│   ├── assembly.md                     # Reserved: assembly procedures
│   └── hardware-validation.md          # Reserved: hardware verification
├── software/
│   ├── README.md                       # Software navigation
│   ├── core.md                         # Implemented Python layers and dependency boundaries
│   ├── ros2.md                         # Reserved: ROS 2 integration
│   ├── firmware.md                     # Reserved: embedded software
│   └── diagnostics.md                  # Reserved: diagnostics
├── theory/
│   ├── README.md                       # Theory navigation
│   ├── modeling.md                     # Four-bar geometry and derivatives
│   └── control.md                      # Reserved: control theory
├── simulation/
│   ├── README.md                       # Simulation navigation
│   ├── design.md                       # Reserved: simulation design
│   └── validation.md                   # Reserved: simulation validation
├── research/
│   ├── README.md                       # Research navigation
│   ├── methodology.md                  # Reserved: research methodology
│   └── benchmarking.md                 # Reserved: benchmark definition
├── experiments/
│   ├── README.md                       # Experiment navigation
│   └── protocols.md                    # Reserved: experiment protocols
├── applications/
│   ├── README.md                       # Application navigation
│   └── architecture.md                 # Reserved: application architecture
├── development/
│   ├── README.md                       # Development navigation
│   ├── getting-started.md              # Contributor setup
│   ├── environment.md                  # Development environments
│   ├── engineering-rules.md            # Enforced Python conventions and verification
│   ├── simulation-preview.md           # Static Gazebo and RViz previews
│   ├── testing.md                      # Python and container checks
│   ├── documentation.md                # Reserved: documentation policy
│   └── troubleshooting.md              # Reserved: troubleshooting
├── operations/
│   ├── README.md                       # Operations navigation
│   ├── safety.md                       # Reserved: operational safety
│   ├── commissioning.md                # Reserved: commissioning
│   ├── maintenance.md                  # Reserved: maintenance
│   └── release.md                      # Reserved: delivery and release
├── platforms/
│   ├── README.md                       # Platform navigation
│   └── compatibility.md                # Verified development environments
└── decisions/
    ├── README.md                       # Decision-record navigation
    └── 0001-floating-base-core-rewrite.md
```

## Ownership boundaries

The following boundaries describe **where work belongs**, not how undecided subsystems must be implemented.

- **Hardware design:** editable mechanical CAD belongs in `robot/hardware/mechanical/cad/`; drawings and manufacturing exports are separated. PCB projects belong in `robot/hardware/electronics/boards/`, while system-level power and wiring reside alongside them in `electronics/system/`.
- **Robotics core** Reusable mathematical and control code belongs in `robot/software/core/src/duk_core/`.
- **ROS integration** Middleware-specific source belongs in `robot/software/ros2_ws/`. The implemented packages are `duk_description` and `duk_gazebo`.
- **Simulation:** general worlds and scenarios belong in `robot/simulation/`, whereas ROS-to-Gazebo integration belongs in `duk_gazebo/`.
- **Research** Reproducible scientific studies, benchmarks and parameter fixtures belong in `research/`.
- **Applications** The Qt experiment and verification interface belongs in `applications/workbench/`. Reusable simulation and verification numerics belong in the robotics core. The gateway and mobile directories reserve space for external interaction.
- **Development infrastructure:** `.github/` owns GitHub workflows, `tools/` owns maintained reusable engineering utilities, and `scripts/` is for ad hoc developer scripts.
- **Verification and data:** component tests live near their implementations; cross-component tests live in root `tests/`. Recordings, computed results and generated outputs have dedicated locations under `data/`.

The [Documentation Index](../README.md) is the navigation entry point. Future technical documents are populated only when the relevant engineering work establishes their contents.
