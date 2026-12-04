# DUK mathematical model

The [four-bar solver](../../robot/software/core/src/duk_core/robot/fourbar.py)
implements the leg geometry, derivatives and inverse position described below.

## Coordinates, units and geometry

The source of established dimensions is
[`duk_leg_geometry.json`](../../robot/config/physical/duk_leg_geometry.json).
The geometry loader converts millimetres to metres. The core uses SI units and
angles in radians.

In the canonical leg frame A=(0,0), +x is right, +y is up, and rotations are
counter-clockwise. D→A has fixed angle −30°. With q the directed angle AB→DA:

$$
\theta_{AB}=\theta_{DA}-q,\qquad
D=-AD[\cos\theta_{DA},\sin\theta_{DA}]^T,\qquad
B=AB[\cos\theta_{AB},\sin\theta_{AB}]^T.
$$

C is the configured physical intersection of circles (B, BC) and (D, CD).
With e=(C−B)/BC and N the 90° CCW operator:

$$
H=B-BH\,e,\qquad O=H+s_O OH\,Ne.
$$

The configured carrier side determines s_O. B, C and O are one rigid carrier;
H is a construction point, not another joint. Both legs use the same solver and
frame without mirroring. The DUK tree maps canonical x and y to torso x and z.

## Velocity, acceleration and inverse position

The loop equations are |C−B|²=BC² and |C−D|²=CD². Writing r=C−B, s=C−D,
their first and second q derivatives give:

$$
\begin{bmatrix}r^T\\s^T\end{bmatrix} C'
=\begin{bmatrix}r^T B'\\0\end{bmatrix},\qquad
\begin{bmatrix}r^T\\s^T\end{bmatrix} C''
=\begin{bmatrix}r^TB''-\|C'-B'\|^2\\-\|C'\|^2\end{bmatrix}.
$$

B''=−(B−A). H/O derivatives follow the same affine rigid-carrier map at each
order. For any moving point p:

$$
\dot p=p'(q)\dot q,\qquad
\ddot p=p'(q)\ddot q+p''(q)\dot q^2.
$$

`leg_second_derivative` returns m/rad²; `point_acceleration` returns m/s².
The loop Jacobian is singular at circle tangency; those configurations are
rejected for derivatives. Numerical tolerances are not physical operating limits.

For inverse wheel position, BO is invariant. A candidate B lies on circles
(A, AB) and (O_target, BO). Each candidate q=θ_DA−atan2(B_y,B_x) is sent through
the existing forward solver and checked against O_target and physical topology.
`inverse_wheel_position` returns all matching principal-angle solutions or raises
an unreachable/singularity error. One leg DOF cannot independently prescribe two
arbitrary wheel coordinates; the implementation does not project an invalid
target onto the trajectory.

## Dynamics

The [floating-base tree](../software/core.md) provides the DUK dynamics and both
treatments of loop closure established by
[ADR 0001](../decisions/0001-floating-base-core-rewrite.md). The
[planar Lagrangian model](../../robot/software/core/tests/oracles/planar_lagrangian.py)
is retained as an independent test oracle.
