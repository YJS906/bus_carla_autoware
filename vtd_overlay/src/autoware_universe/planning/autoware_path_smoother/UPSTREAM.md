Source: autowarefoundation/autoware_universe, commit b10300980e9009e61721808de13dbc27b414f1a3, planning/autoware_path_smoother (0.52.0).
Copied from the clean local checkout at /home/a/autoware/src/universe/autoware_universe.

Local change: velocity transfer uses geometric nearest segments along the input path, preserving accumulated segment offsets. A cached rear anchor whose heading no longer matches the changed reference must not borrow zero velocity from a distant, heading-compatible future stop. Explicit stop insertion, stop propagation, optimization validity and downstream full-body boundary/collision checks remain unchanged.
Regression fixture: log/bus-auto-50-20261103/attempt-34/s06-path-fixture.json. Native baseline reproduces the all-zero output at sim1146.85; candidate verification is recorded separately.

Endpoint stop correction: an input stop coincident with the output endpoint is retained using the pre-existing1e-6m isSamePoint predicate before the strict projected-length comparison. This repairs9/50 recorded S02 frames that previously lost the endpoint zero. All445 regression frames retain required stops; S06 erroneous all-zero frame is removed.
