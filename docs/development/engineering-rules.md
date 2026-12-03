# Engineering Rules

These conventions apply to the Python library, ROS adapters and development tools.

## Ownership and dependencies

Follow the [repository layout](../architecture/repository-layout.md) and the
[core dependency boundaries](../software/core.md). Keep robot-independent tree
algorithms in `multibody`, DUK geometry and assembly in `robot`, and loop and
wheel geometry in `constraints` and `contact` respectively. Generic discrete
LQR belongs in `control`. ROS lifecycle code stays in the ROS packages.

Keep one implementation of each equation or policy. Import explicit public
functions from their owning module. Underscore modules/functions are private;
production callers in another package should not depend on them. Keep import-time
work small and preserve the geometry API without optional research dependencies.

Use small functions or cohesive state objects when a routine combines distinct
responsibilities. Mathematical derivations may remain sequential when splitting
them would obscure the equations. Use named result fields for data passed between
stages, and document units, coordinate order, assumptions and failure outcomes at
public boundaries. Add type annotations when introducing or changing public APIs.

## Python

Python code targets the package's declared minimum version, currently 3.10.
[Ruff configuration](../../ruff.toml) sets one import, lint and formatting policy
for Python files. The `dev` extra pins the Ruff
version used in CI. Tests may delay scientific imports until after
`pytest.importorskip`; that exception is documented in the Ruff configuration.

From the repository root:

```bash
python -m pip install -e './robot/software/core[test,verification,dev]'
ruff check .
ruff format --check .
```

Use `ruff check --fix .` and `ruff format .` to apply supported mechanical changes,
then review the diff.

## Verification and evidence

Run focused regressions during implementation, then the relevant package and
integration checks before committing. Use shared pytest fixtures instead of
importing another test module. Preserve existing behavioral assertions during
refactoring. Numerical changes need independent physical identities or measured
reference cases; a second transcription of the implementation is insufficient.

The root pytest configuration collects core, workbench, adapter and tool tests.
`QT_QPA_PLATFORM=offscreen python -m pytest -q -m 'not ros'` runs the suite
without ROS and includes longer benchmark tests marked `slow`.
Tests that require a ROS runtime use the `ros` marker. [Pytest configuration](../../pytest.ini).
The simulation workflow checks the live TF and Gazebo endpoints in the configured
container. Report skipped or unavailable runtime checks explicitly.

Keep synthetic study inputs separate from physical measurements. Document the
conditions of numerical results and stop cases. Real hardware operation, flashing
and deployment require explicit authorization under the repository's agent rules.

[Testing commands and CI scope](testing.md).
