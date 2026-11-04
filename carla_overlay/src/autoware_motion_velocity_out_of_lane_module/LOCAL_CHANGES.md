# Local stop-decision lifecycle correction

Source: Autoware Universe 0.52.0, workspace upstream commit
`b10300980e9009e61721808de13dbc27b414f1a3`.

The Town05 50-vehicle attempt 25 recorded a confirmed stop at simulation time
979.1, disappearance at 980.1, and a new stop only 0.94 m away at 982.1. An
isolated 120-frame replay reproduces this sequence with the installed baseline.

Keep an active stop while the collision remains confirmed but a new feasible
stop pose cannot be found. Clear previous-decision state when the stop is
released, and populate ego velocity so the existing feasibility condition runs.
The collision geometry, TTC thresholds, duration thresholds, safety margins,
minimum braking calculation, and full vehicle dimensions are unchanged.

Regression tests cover retaining an active stop during a continuing conflict,
releasing it after the existing one-second clear interval, and resetting the
previous-decision stopping-distance exception. Recorded replay results are in
`log/bus-auto-50-20261103/attempt-25/mvp983-*.jsonl.gz`.

This replay is open loop: it does not prove closed-loop stopping or a full-lap
pass. Those must be established by a subsequent continuous driving trial.
