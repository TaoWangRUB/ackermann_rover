# Marks beside the rover stay on the obstacle maps (task tracker)

## 1. Change
- [x] 1.1 `config/nav2_params_free_drive.yaml`: the body alone erases, the margin is a cost, MPPI checks the body, the global costmap is a 30 m rolling window, the collision monitor keeps its zone.
- [x] 1.2 `launch/nav2_bringup.launch.py`: the file is used only with MPPI, without lanes and with the package's `nav2_params.yaml`; the "Nav2 drive" line names it.
- [x] 1.3 `navigate_to_pose_{reversible,forward_only}.xml`: clearing keeps the 1.0 m square around the rover.
- [x] 1.4 Tests: `test_free_drive_launch.py`; parameter source counts in the two other launch tests.

## 2. Checks
- [x] 2.1 Launch tests of `ackermann_nav2_bringup`: 128 passed (2026-12-20).
- [x] 2.2 Bench, Nav2 1.3.11's planner, nine places beside a 7 cm bottle (gap 1, 2.5, 4 cm): the bottle stays marked 9/9 (before 5/9), a plan 9/9 (before 1/9 when the bottle is also in `/map`), a false mark under the rover erased 9/9, with room 6.4 cm at the closest (before 4.6 cm).
- [x] 2.3 Bench, the recovery's clearing: the bottle beside the rover stays in both costmaps 3/3, a far one is cleared; the old clearing erased it 3/3.
- [x] 2.4 Simulator, PX4 Rover Speed Rate, the rover's speeds, up beside a 7 cm post and past it to a goal 1.2 m ahead and 0.5 m to the post's side, one run per place:

  | | before | change without the window | change |
  |---|---|---|---|
  | post marked, local / global costmap | 2/3, 1/3 | 6/6, 2/6 | 6/6, 6/6 |
  | goal reached | 2/3 (one "Start occupied") | 5/6 | 5/6 |
  | touched the post | 0/3 | 1/6 | 1/6 (gap 1 cm, 1.0 cm) |
  | plans through the post, six goals per place | 4/18 | 8/36 | 4/36 |

- [ ] 2.5 A gap of 1 cm: one of two runs turned into the post, touched it and stood still. Expected limit of 5 cm cells (the part of an object that shares a cell with the body's edge is erased), not solved.
  - 2026-12-29, nothing built, and why: the cause is known (above), and each remedy changes what the rover's body erases from its obstacle maps or what its planner checks: a body outline smaller by part of a cell for erasing (it would also be the outline MPPI checks, unless the two are separated in a layer of our own), or cells finer than 5 cm near the rover (CPU on the Jetsons, task 2.7). That is the rover's free-drive behaviour, in a file the rover uses, and a choice between two risks (a false mark at the body's edge that stays, or a real object there that is erased); it is not taken without a rover that drives. The same grid limit showed in bay parking this week (add-bay-parking 6.4: one box, half a cell apart on the two costmaps). Not run again: one more run of a known limit shows nothing new. Open.
- [ ] 2.6 Simulator, a recovery while the rover is stuck beside the post: not shown (the one run had driven past it; the second attempt stopped before its trial, the hand drive to the start place did not arrive, cause not known). The bench shows the clearing itself (2.3).
- [ ] 2.7 CPU of the wider inflation, the body check and the window on the Jetsons: not measured (laptop, planner only: 2.9 % of a core against 2.7 %).
  - 2026-12-29, measured on bulbasaur (the Jetson Nano, no GPU in its container), standing, disarmed, no goal, before and after its update from 208fa2d (without this change) to 4d62646 (with it: the launch line names `free driving: nav2_params_free_drive.yaml` after the update and not before). Share of one core, mean of 12 readings of 10 s each (lowest to highest): `controller_server` 15.0 % (14.6 to 15.4) before and 15.0 % (14.8 to 15.4) after; `planner_server` 14.1 % (13.7 to 14.5) before and 15.8 % (15.4 to 16.2) after; `collision_monitor` 9.5 and 9.2 %; the whole board 5.3 % idle before and 4.7 % after. So nothing is seen at the controller server (the local map), and 1.7 points more at the planner server (the global map). That difference is not attributed: the map was a new one 14 minutes after power-on before, and the same map 40 minutes older (2 MB) after, and everything else between the two commits came with the update too. Not measured: with a goal under way (planning and the body check along a path; a goal to the rover was not approved), and arcanine (the Xavier). Stays open. Evidence `artifacts/ai/open-tasks-sim/bulba3/` (`1_avg_before.txt`, `4_avg_after.txt`, the raw `top` output beside them; not in git).
- [ ] 2.8 Rover: drive up beside a bottle, it stays on the Ego view and the next goal is reached. Not tested on the rover.
