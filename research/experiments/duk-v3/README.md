# DUK v3 synthetic parameter fixture

[synthetic.json](synthetic.json) provides the planar and transverse rigid-body
parameters and leg mounts used by the floating-base core tests. Its provenance
is `synthetic_research_only`. The loader reads the `planar` and `spatial`
sections, and the tests use the same
[canonical leg geometry](../../../robot/config/physical/duk_leg_geometry.json)
as the ROS descriptions.

The [core reference](../../../docs/software/core.md#verification) lists the
comparisons that use the fixture. The
[unidentified parameter template](../../../robot/config/physical/duk_planar_parameters.example.json)
records physical inputs separately.
