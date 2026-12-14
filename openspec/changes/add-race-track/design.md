# Design: race tracks and a 10 m/s simulator profile

Full design with numbers and sources: `artifacts/ai/race-track/design.md` (2026-12-13).

## Decisions

- D1 Straights and arcs, no new piece type: Monza fits within 7.2 cm max (1.4 m full scale).
- D2 One lane, no centre line; lane centre = road centre (race line out of scope).
- D3 `sim.track` with 2 m floor tiles near the lanes and barriers 0.30 m high, 0.5 m beyond
  the edge lines: one hall texture would be 15.7k x 27.2k px.
- D4 Race profile separate file; 3.0 m/s^2 lateral; collision check 2.2 m kept and stated as
  insufficient above 2.1 m/s; no obstacle scenarios at speed.
- D5 Wheel range 12.5 m/s at full throttle gives 5.2 m/s^2 of headroom at 10 m/s.
  PX4's gz bridge sends (output - 100) rad/s from unsigned outputs, so the range cannot pass
  +-100 rad/s (a negative SIM_GZ_WH_MIN1 wraps, measured p0_wh_range_probe.txt). The PX4 fork
  adds SIM_GZ_WH_SCALE (simulator bridge only, default 1.0 = PX4's mapping; local branch
  sim/gz-wheel-scale), 3.25 under --race-wheels; the URDF wheel limit is 400 there (Gazebo
  enforces it), 100 otherwise. Without --race-wheels every value stays as before; the start
  script sets SCALE 1.0 and RO_SPEED_LIM 2.5 (airframe 51000's) on each start because SITL keeps
  parameters across restarts. A race-wheels session fits no other scenario.
- D6 Lane fits at 15 Hz; markers at braking zones; along drift checked with --sim-odom-drift.
- D7 Simulator-only, refused outside a simulator session.

