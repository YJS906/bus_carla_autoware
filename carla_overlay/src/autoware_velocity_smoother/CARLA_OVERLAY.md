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
