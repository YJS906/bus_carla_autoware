# CARLA bus velocity smoother overlay

Upstream: autowarefoundation/autoware_core, tag 1.9.0,
commit f25f83c632c1984ec276c894c41857d4abc0dad8.

This bus overlay refines the arc-domain jerk reference using the solved
velocity when it differs from the speed envelope. Initial motion, all speed,
acceleration and jerk limits, slack penalties, and mandatory stops are retained.
The correction addresses nonphysical interior negative squared speeds observed
in the Town05 bus test. It does not impose a minimum forward speed.

The recorded limit-dip regression fails with the upstream library. Regression
tests also retain mandatory stops and standstill under braking. Full recorded
sequence replay still contains residual brief zero-speed profiles; no complete
resolution or successful continuous 50-NPC lap is claimed by these unit tests.

The 2026-11-24 Town05 recording isolated another interior stop: the QP produced
negative squared speed 2.8 m ahead while its input envelope there remained
2.35 m/s. Such a result now follows the existing solver-failure path, retaining
the forward/backward jerk-filtered profile instead of converting the negative
value to a new zero-speed point. Actual zero input points and the terminal stop
are retained. Limits, slack weights, collision logic and vehicle geometry are
unchanged. The `1e-6` squared-speed tolerance is a numerical validity check;
there is no minimum forward-speed clamp.

`test_data/positive_limit_false_stop.csv` captures the exact smoother input and
initial velocity/acceleration. It reproduces the failure before the change;
the regression also verifies a real stop inserted into that same geometry.
An isolated 100-input replay collected all 600 stage messages. In the measured
67-output window, zero-speed profiles within 25 m fell from eight to zero.
The replay uses an explicit 20 km/h external-cap and autonomous-mode assumption
because those two inputs were not recorded in the original bag. This is not
proof of live-road completion or comfort.

For offline diagnosis, setting `CARLA_SMOOTHER_TRACE_DIR` to an existing directory
writes per-call input CSVs and raw QP squared-speed results. It is unset in normal
operation. Failed numerical experiments (more iterations, finer sampling,
trapezoidal integration and changed objectives) are not deployed.

An opt-in `forward_reference_curvature_only` candidate addresses a separate
recorded low-speed cause. Spatial replanning can rewrite the path behind the
rear axle. Centered curvature and steering derivatives across that historical
join imposed a 1 m/s speed limit despite a smooth forward recovery path.
The candidate estimates forward derivatives from the nearest current path
sample onward. It keeps every resampled pose, input stop, acceleration limit,
steering-rate limit and jerk constraint. The existing estimate is retained if
a complete forward stencil is unavailable; reverse motion uses the old path.
The parameter defaults to false. New nonvirtual methods preserve SmootherBase's
existing layout and virtual interface for other planning consumers.

Build the diagnostic image with `docker/carla/Dockerfile.bus-forward-curvature`.
Its five CTest suites passed, including the recorded-history fixture, a real
circular turn, mandatory zeros and short-horizon/default fallback. In an
isolated 198-input replay, the default-off branch reproduced all 1,188 baseline
messages exactly. With the candidate enabled, the selected steering-filter
ceiling rose from 3.6 to 11.338 km/h; all 396 pre-optimization filter geometries
and their existing zero-speed points were preserved. This is a speed-envelope
result, not an achieved road speed: replayed odometry remains fixed. Live
tracking, genuine turn sequences, comfort and route completion must still be
validated before adoption. Evidence is in
`log/realistic-20261125-traffic40-coherent1/forward-curvature-replay-comparison.json`.
