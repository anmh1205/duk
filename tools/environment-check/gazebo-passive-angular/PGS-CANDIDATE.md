# PGS contact candidate: does the passive mechanism survive impact?

The [original native result](https://github.com/anmh1205/duk/actions/runs/48634718019)
remains **rejected**: the eight rigid controls passed, but none of the eight
primary-Dantzig passive cases completed the benchmark. A subsequent
[no-contact diagnostic](https://github.com/anmh1205/duk/actions/runs/48648858405)
observed the full 240 ms for all four primary-PGS closed-loop offset cases.
Those cases had no floor contact. They motivate a new experiment; they do not
substitute for a single near-floor measurement.

The [candidate workflow](../../../.github/workflows/public-passive-pgs-contact.yml)
uses the same public synthetic seven-link fixture and native observer as the
[original experiment](README.md), with the DART primary solver set to PGS.
It keeps both timesteps, both declaration orders, the passive and rigid
topologies, near and offset floors, and the frozen force, momentum, closure,
and articulation gates. All **16** cases must pass. The active Gazebo server
has to report startup selections consistent with the candidate; this does not
instrument DART's choice of solver or fallback on individual timesteps.
The original smoke workflow is neither replaced nor rerun by this job.

## Identify the exact trial

The isolated branch is `ci/duk-passive-pgs-contact` in the public
`anmh1205/duk` repository. Every push to that branch is checked against base
`a5d7cc02e36e2ac25430b139bee33608e8a7abfa`, tree
`d32849ccc1a30c7acd15b4408497ac22cc3e33c0`. Six files may be edited relative to the base: the
fixture, runner, and closure scorer (`fixtures.py`, `run_passive.py`,
`closure_gate.py`), and their three test files. Only this
document and the candidate workflow may be added. The preflight also rejects
merge commits, other changed paths even if later reverted, and untracked
(including ignored) files. The observer, momentum scorer, original workflow,
public source model and build environment retain their base bytes. A separate
digest pins the reviewed closure scorer, including every frozen threshold.

The [first PGS capture](https://github.com/anmh1205/duk/actions/runs/48651822123)
passed all individual mechanical checks but **failed CI** at exact report
replay. In its half-millisecond passive impact pair, identical native
kinematic inputs produced different last bits of the reported B-hinge
pose/rate discrepancy. The two values can be reproduced from those same
inputs with vector and scalar `atan2`. New runs compute each twist and tilt
angle using scalar `math.atan2` before the original unwrapping and scoring;
they do not round data or loosen comparisons. The archive schema is unchanged:
the exact-checkout source manifest distinguishes versions. Replaying the old
archive with a changed scorer must fail; only a new capture and exact replay
can qualify the change on this fixture.

Start with the Actions summary's full checkout SHA, run ID/attempt, observed
container and image IDs, capture result, replay result and file digests. The
image ID is local Docker identity, not a published registry digest. Acquisition
uses the sourced ROS 2 Jazzy image, the native Gazebo Sim 8.15.0 server and its
DART engine; the raw archive and derived report, not a CLI version alone,
establish the observed startup details. Raw and report have distinct PGS
schemas; a historical Dantzig report is not this candidate.

## Replay the bytes that were published

1. Download **`public-passive-pgs-contact-RUN_ID-ATTEMPT`** from that exact run.
   Extract its files directly into a directory named **`public-passive-RUN_ID-ATTEMPT`**.
   The candidate artifact name is distinct; the inner directory name is the
   common runner convention. Keep `public-passive-raw.json.gz`,
   `public-passive.json` and `SHA256SUMS` together. A failed acquisition may
   have only a partial snapshot or no artifact.
2. Compare the digests with the run summary. From the matching checkout in
   the sourced simulation environment, set the real values below; all
   placeholders must be replaced:

   ```bash
   set -euo pipefail
   key=RUN_ID-ATTEMPT
   rev=FULL_COMMIT_SHA
   out="/path/to/public-passive-$key"
   test "$(git rev-parse HEAD)" = "$rev"
   (cd "$out" && sha256sum --strict --check SHA256SUMS)
   python tools/environment-check/gazebo-passive-angular/run_passive.py \
     --verify "$out" --run-key "$key" --revision "$rev" --expected pass
   ```

   Use `--expected reject` for an unsuccessful capture with both evidence files.
   Replay re-derives the report for the attempt from the compressed raw bytes
   and checks the report against it. A reproducible rejection leaves the job failed. A
   setup, transport or process failure can reproduce without establishing
   anything about impact mechanics. A missing report, incomplete replay,
   successful unit tests or an artifact upload is not a mechanical pass.

Even a fully passing capture and replay would establish numerical consistency
**only for this synthetic configuration**. The cylinder is rigidly attached,
not an independently spinning wheel. No claim follows about rolling,
experimental accuracy, private R42 CAD, torque/controller performance, ROS
topic-bridge coverage, or the physical robot.
