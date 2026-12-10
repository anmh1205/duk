# Public isolated-wheel normal impulse

This experiment asks one question: **over a fixed set of Gazebo physics steps,
does the native vertical contact impulse account for the falling wheel’s change
in vertical momentum after removing gravity?** It concerns one unactuated,
synthetic 1 kg cylinder, not the R42 robot or a measured tire. It does not
establish peak force, a continuous contact law, controller performance, or
accuracy against hardware.

## Experiment and decision

Use the [existing touchdown control](../gazebo-touchdown-observer/README.md)
unchanged: 20/80 mm full wheel widths at both 1 ms and 0.5 ms, plus the 80 mm
offset-ground no-contact control at each step size. Each generated world is
byte-identical to its reference derivative except for one additional
observation plugin. It enables link velocity reporting, not actuation. The original observer, native event and transport gates are
reused. For each derivative, both the adjacent first-pair bracket and first
stock contact stamp must match the separately run, uninstrumented same-attempt
control. Offset controls must have no pair while the wheel crosses the plane.

The sidecar reports native mass, vertical center-of-mass velocity, gravity,
collision entities and the **signed** vertical body-1 force for each contact
point. Only the named wheel–ground pair is allowed. A missing component, a
reported point with a missing wrench, a true empty pair list and a measured
zero force are not interchangeable. Native and touchdown rows must match by
step and identity. The fixed test window is (80, 120] ms; velocity at 80 ms is
the initial boundary, not an extra force sample. For a step of duration Δt,

    J_contact = s × Δt × sum(F_body1,z)
    J_reference = m × (v_z[k] − v_z[k−1]) − m × g_z × Δt

The sign s is selected **once** using the 20 mm / 1 ms reference and retained
for every other case; both reference sign candidates are reported. Each
step's absolute error must be ≤0.005 N·s, and every prefix and the complete
window ≤0.015 N·s. Each positive trial must have at least 0.2 N·s for both
signed contact and reference impulse. The [gate](impulse_gate.py) is the
executable definition. This is a check of two observables from the **same**
engine, not independent physical validation.

## Evidence and replay

The [public CI workflow](../../../.github/workflows/public-synthetic-r42.yml)
runs the unchanged touchdown suite first, then builds both observers together
in a new work directory in the existing Jazzy/Harmonic simulation image.
The original streamed log identifies the full engine path after plugin load;
in the same image the runner runs `ldd` on that file, traces symlinks, identifies the linked
DART core, hashes both resolved files and checks the actual owning Debian
packages and their installed CMake versions (gz-physics 7.9.0, DART 6.13.2).
This qualifies the linked backend; the detector and solver entries in the
world are requests, not an independent engine readback. The Harmonic
[DART plugin build](https://github.com/gazebosim/gz-physics/blob/gz-physics7_7.9.0/dartsim/CMakeLists.txt)
links the DART libraries. The Gazebo [native contact population](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/physics/Physics.cc)
is upstream of both the native component and stock contact messages.

The `public-native-impulse-evidence` artifact contains:
- `public-impulse.json`: exact checkout and source hashes, plug-in/engine hashes,
  original event verdicts and, on acceptance, both calibration candidates and
  the complete per-step ledger for all six cases.
- `public-impulse-raw.json.gz`: generated worlds, verbatim server text, endpoint
  receipts, compiler output, loader/dependency evidence and a bundled copy of
  the separate uninstrumented control. The report hashes these compressed bytes.
  A rejected run stays rejected; its raw measurements or build diagnostics are
  retained when capture reached the reporting stage.

From the exact reported checkout, replay **without Gazebo** after extracting
the two artifact files to the same directory:

```sh
python tools/environment-check/gazebo-impulse-observer/run_impulse.py \
  --verify /path/to/extracted-artifact --run-key RUN_ID-ATTEMPT \
  --revision FULL_COMMIT_SHA --expected pass
```

For a rejected CI run use `--expected reject`; this verifies reproducibility
of the rejection and does not convert it into acceptance. The job summary
omits the long ledgers; the downloadable report does not.

To capture inside the sourced simulation image, first run the linked original
touchdown tool into a **new** directory named `public-touchdown-RUN_ID-ATTEMPT`,
using its standard filenames `public-touchdown.json` and
`public-touchdown-raw.json.gz`. Then, from the checkout root:

```sh
python -m pytest -q tools/environment-check/gazebo-impulse-observer/
python tools/environment-check/gazebo-impulse-observer/run_impulse.py \
  --run .local/simulation/public-impulse-RUN_ID-ATTEMPT \
  --control-dir .local/simulation/public-touchdown-RUN_ID-ATTEMPT \
  --run-key RUN_ID-ATTEMPT --revision FULL_COMMIT_SHA
```

Replace the ID/attempt with positive integers and the SHA with 40 lowercase hex
digits. Capture refuses to reuse its output directory. Unit tests fabricated
from signed force/velocity data are not native simulation evidence.
