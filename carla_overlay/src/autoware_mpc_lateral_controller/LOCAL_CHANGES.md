# CARLA bus lateral curvature correction

Base: Autoware Universe 0.52.0, commit
`b10300980e9009e61721808de13dbc27b414f1a3`,
`control/autoware_mpc_lateral_controller`.

The optional `forward_reference_curvature_only` parameter defaults to false.
When enabled during forward driving, curvature fitting for points at and ahead
of the nearest trajectory point excludes geometry behind that point. Spatial
replanning can rewrite the historical join while keeping the forward path
continuous; centered fitting otherwise produces feedforward steering toward
a curve already behind the vehicle. Position, yaw, velocity, stop history,
reverse behavior, steering constraints, and validity checks remain unchanged.
Short tails retain the original calculation.

Regression tests cover a rewritten curved history with a straight future,
constant-radius curvature preservation, and short-tail fallback. Recorded
attempt-26 controller inputs are replayed separately; replay does not prove
closed-loop lane keeping or complete-route correctness.
