# Appliance mode: task tracker

On `main`. See `design.md` for the contracts.

## 1. Contracts

- [x] 1.1 Extend `rover_health.proto` on both sides: `ReadinessItem`, `Readiness`, `RoverHealth.readiness`, `CamStatus.brightness`, `Px4Status.rc_connected`.
- [x] 1.2 Fix the drive-mode status topic, the supervisor state file and the part ids in `design.md`.

## 2. Automatic drive mode (`px4_bringup`)

- [x] 2.1 `DriveModeSelector`: the rules of design D1 without ROS dependencies, with gtest cases for every rule.
- [x] 2.2 ROS glue: PX4 status, failsafe flags and command ACK in; `VEHICLE_CMD_SET_NAV_STATE` and `/px4_modes/drive_mode_status` out.
- [x] 2.3 Wire it into the four rover mode mains behind `auto_activate` (default off); launch argument.
- [x] 2.4 `rover-px4-bringup` unit passes `auto_activate:=${ROVER_AUTO_DRIVE_MODE}` (default true).

## 3. Readiness (`rover_monitor`)

- [x] 3.1 `px4_probe`: failsafe flags, remote control state, PX4-side reason codes.
- [x] 3.2 `cam_probe`: colour image brightness from a sparse sample.
- [x] 3.3 Readiness evaluator without ROS dependencies, with gtest cases for every item and state rule.
- [x] 3.4 Aggregator: drive-mode status, supervisor state file, startup grace, bench mode; readiness in `RoverHealth`.
- [x] 3.5 Telemetry: readiness, brightness and remote control state in the protobuf.

## 4. Control Center

- [x] 4.1 Arm gate uses `ready_to_arm` and answers with the rover's reason; falls back to `px4.armable` for a rover without readiness.
- [x] 4.2 Drive readiness strip: automatic drive mode step, blockers with part, message and action, warnings, banner per state.
- [x] 4.3 `dashboard.hosts`: the page listens on several addresses.
- [x] 4.4 InfluxDB: brightness and readiness state.
- [x] 4.5 Tests (pytest, `node --test`) and a rebuilt `ui/dist`.

## 5. Self-healing

- [x] 5.1 Input gates of 2026-11-20: SLAM and Nav2 wait for valid odometry; the T265 unit starts on IMU data; non-finite odometry is dropped.
- [x] 5.2 `supervisor_policy.py`: ladder and rules without I/O, unit tests with a fake clock.
- [x] 5.3 `supervisor.py`, `health_feed.py`, `rover-supervisor.service`; state file; dry-run and pause.
- [x] 5.4 Installer and `status.sh` know the supervisor and the new settings.
- [x] 5.5 Tracking camera row "no odometry, not too dark" (45 s, 2 per hour, the T265 group action), counted only after the T265 delivered odometry once since its (re)start; several rows per part in the engine; tests. From the rover's 2026-12-17 stall (odometry stopped in normal light, IMU publisher stayed, a "Cameras" restart cured it).
- [x] 5.6 Seen on the rover: the supervisor restarts the T265 group by itself after a stall of its odometry in normal light, and does nothing in a dark room.
  - 2026-12-28, read from bulbasaur's journal (nothing was run or changed on the rover): the first half was seen on bulbasaur on 2026-12-22, by itself. 11:04:50 "tracking_camera: no odometry, not too dark (rover-t265.service is active); acting when it has lasted 45 s"; 11:05:30 "for 45 s -> restarting the tracking camera (try 1 of 2)": the supervisor stopped the tracking camera, the depth camera, mapping and navigation, waited 20 s and started them; 11:06:05 "done; leaving tracking_camera, depth_camera, slam, navigation alone for 480 s"; 11:06:21 "good again 16 s after the action" (91 s from the first line to good). It was the only action in the journal (2026-12-21 21:31 to 12-28 15:21, with nothing logged between 12-22 16:47 and today's power-on); nine shorter gaps of the camera (6 to 8 s, no IMU data or no odometry) ended before the 45 s and got no action. What stalled the camera on 12-22 is not known; "not too dark" is the supervisor's own reading of the light, the room's light was not measured apart from it; the rover stood, disarmed. Open: the dark room (the supervisor does nothing there), and arcanine. Evidence `artifacts/ai/open-tasks-sim/bulba2/3d_supervisor_full.txt` lines 90 to 102 (not in git).
  - 2027-01-02, open, needs the rover: only the dark room is left. The restart by itself was also seen on arcanine, on 2026-12-19 (read from its journal; disarmed by then): at 16:43:02 CET the supervisor logged "tracking_camera: no IMU data" and "no odometry, not too dark" after a USB hub had dropped the tracking camera, at 16:43:42 "no IMU data ... for 46 s -> restarting the tracking camera (try 1 of 2)", at 16:44:31 "good again 12 s after the action". Evidence `artifacts/ai/xavier-arcanine/event_boot_supervisor.txt` lines 18 to 30, the hub in row 8 of `decisions.tsv` beside it (not in git). Next step at the rover: arcanine or bulbasaur standing, disarmed, with no fault on the page, all lights off for 3 minutes (the row acts after 45 s); passes when the page says "It is too dark for the cameras." and the supervisor restarts nothing. Noted with it: whether the tracking camera still delivered odometry in the dark (the depth camera's projector may keep it going, and then "nothing restarted" says less).
  - 2027-01-02, later the same day, closed from bulbasaur's own records of 2026-12-29 instead of the step in the note above: the records were read on 2027-01-02 from its telemetry database and its journal, nothing was run or changed on the rover, and the page's line was not seen ("Not shown" below). From 16:00 on it was disarmed in every sample; it was on the bench and on `main` 4d62646 earlier that day (the notes under 6c.8 and 6c.5). The light is the depth camera's picture brightness, one sample a second; the readiness rule compares it with 8.0 (`readiness.dark_brightness`), and while the depth camera delivers pictures darker than that, the readiness carries "It is too dark for the cameras." and the supervisor's odometry row reads good. Times in CET.
    - The pose goes away: from 16:00:00 to 17:00:20 no sample was at or above 8.0 (between 0.24 and 0.62 from 16:40 to 16:50). At 16:42:07 the odometry relay logged "Dropping odometry with a non-finite pose from /t265/odom (1 so far): no output and no TF until the source tracks again", and again every 30 s up to 16:55:07 (155996 dropped by then, 200 a second). `px4_vision_odom` logged "Odom topic silent for 5.1 s" at 16:42:12, RTAB-Map logged "Did not receive data since 5 seconds!" from 16:42:15, every 5 s without a gap up to the restart below, and the planner logged a transform extrapolation error about once a second (102 lines from 16:41:30 to 16:44:00, 120 from 17:10 to 17:12, none from 19:30 to 19:32). The depth camera went on delivering (colour and depth at 27 frames a second or more in every 10 minutes up to 17:20). Up to 16:55 this says nothing about the dark rule: the monitor counts every message on `/t265/odom` as odometry, whatever its pose (`cam_probe.cpp`, `on_odom`), so the supervisor's row had nothing to act on in any light, and its status lines of 16:43:28 and 16:53:29 list the tracking camera as good.
    - Nothing is done in the dark: after 16:55:07 the relay logged no further line, so no message came on `/t265/odom` any more, and RTAB-Map still had no data. From then to 17:00:20 (almost 5 minutes) and from 17:01 to 17:22 (21 minutes) every sample was below 8.0. The supervisor's status lines of 17:03:30 and 17:13:30 read "status: watching, health 1.0 s old; good: ... tracking_camera ...; not good: -", and it logged no symptom and no action.
    - The same evening with light: from 17:00:20 on, 25 samples of that minute were at or above 8.0, and at 17:00:39 the supervisor logged "tracking_camera: no odometry, not too dark (rover-t265.service is active); acting when it has lasted 45 s" (two spells, of 8 s and 9 s). So the row's "only after the T265 delivered odometry once" condition was met. Samples at or above 8.0 came back at 17:22 (135 of the 180 from 17:22 to 17:25): the row came back at 17:22:25 (spells of 28, 7, 15 and 24 s), and the spell from 17:23:59 lasted: 17:24:38 "for 45 s -> restarting the tracking camera (try 1 of 2)", 17:25:21 "good again 10 s after the action". RTAB-Map's last warning came at 17:27:48. Before the restart the pose had not come back in 42 minutes (by the relay's lines and RTAB-Map's warnings).
    - A second stretch, weaker: RTAB-Map's warnings ran from 18:36:38 to 18:39:03 and from 18:45:58 to 19:04:18 (246 lines); the last sample at or above 8.0 was at 18:39:06. The relay logged no line in it, so the camera sent no messages with non-finite poses then. The supervisor's status lines of 18:43:34 and 18:53:35 read "not good: -", and it logged no symptom and no action. That the odometry was the missing input here is inferred from the first stretch, not read. RTAB-Map had data again from 19:04 without a restart, in a picture still below 8.0 (the highest sample 7.05).
    - From 19:00:00 to 20:13:41: 4419 samples, none at or above 8.0, eight status lines, no symptom, no action. RTAB-Map had data from 19:04:18 on, so most of this time shows only that nothing is done while the tracking camera delivers in the dark (as it did from 16:00 to 16:42). Two of the status lines (19:03:36, 19:53:39) rate the tracking camera "not good"; by the code that is not the odometry row while it is dark, and which check it was is not known.
    - Not shown: the page during that time. Its "too dark" line follows from the measured brightness by `draft_too_dark` in `readiness.cpp`; the page was not free of faults either (readiness state `CHECK` in every sample: the bench has no battery, and the tracking camera's "does not answer" alert came 2071 times that evening). The supervisor wrote no line after 20:13:41 although the journal of that boot runs to 21:14:58: not explained, and that hour is not counted. What made the pose go away at 16:42:07, and what brought the data back at 19:04, is not known. Arcanine: not tested in the dark.
    - Seen beside it, outside this task: while the tracking camera sends messages with non-finite poses, the monitor reports its odometry as arriving, so the row "no odometry, not too dark" cannot fire in any light. On this evening that lasted 13 minutes (16:42 to 16:55), in the dark; in light such a camera would not be restarted.
    Evidence `artifacts/ai/all-open-0102/wp17_dark_room/` (not in git): `read.md`, `commands.md`, the database answers `dark_1229.out`, `dark_1229_fine.out`, `dark_1229_edge.out`, `dark_1229_round2_db.out`, the journal readings `sup_1229.out`, `dark_1229_slam.out`, `dark_1229_units.out`, `dark_1229_gap.out`, `dark_1229_round2.out`, `dark_1229_round3.out`, and the two reviews of this note, `review.md` and `review_round2.md`.

## 6. Away from home

- [x] 6.1 `Dockerfile.prebuilt` and the rover compose override.
- [x] 6.2 `install_rover_control_center.sh` with the mirror bridge and a dry-run.
- [x] 6.3 `install_rover_hotspot.sh` with a trial that undoes itself. Tried on the rover 2026-11-22: the trial failed safely (removed itself, station untouched); the kernel refused to bring ap0 up (EBUSY), see below.
  - 2027-01-02, closed by decision: the network service of design D6 (6b.2, installed by `scripts/install_rover_network.sh`) stands in the place of this script, which was never committed. Why: the rover's Wi-Fi card refused the second interface the script needs, next to the joined one (2026-11-22, EBUSY), so the task as worded cannot be done on this hardware. Not built of this task's text: `install_rover_hotspot.sh`; the rover's own network beside the joined one (it replaces it on `wlan0`); the script's trial that brings the network up without keeping it and removes it after a timeout unless confirmed. What the service has for that is D6 rule 6 (back to the mode before when no device joins within 180 s), which 6b.6 still has to show with a phone.

## 6b. Rover network chosen on the page (design D6, user's go 2026-11-22)

- [x] 6b.1 Contract: NetworkStatus, SetNetworkMode, CMD_SET_NETWORK_MODE in both protos; request/state/vehicle files in design D6.
- [x] 6b.2 rover-network.service: policy (rules 1-8) + executor + installer `install_rover_network.sh` (profile `rover-ap` on wlan0); replaces `install_rover_hotspot.sh`.
- [x] 6b.3 rover-wifi-watchdog stands down while the rover network is up (rule 9).
- [x] 6b.4 rover_monitor: command `rover/cmd/network` (refused while armed), request file, vehicle file, `RoverHealth.network`.
- [x] 6b.5 Control Center: gate, gateway topic, Network card with confirm step and countdown; mirror bridge carries `rover/cmd/network`.
- [ ] 6b.6 Rover, disarmed: install in `auto` (stays on home Wi-Fi), switch to the rover network from the page, a phone joins `rover` and opens 10.43.0.1:8080, switch back; revert after 180 s without a device. Done 2026-11-22: installed in `auto`, the rover stayed on PangMi (rule 3), both pages show the network status, a `set_network_mode auto` from the page went page -> rover_monitor (ack 72 ms) -> service (`last_result=ok`). Pending: the phone test (the user does it later), i.e. whether NetworkManager 1.22 runs the access point on the 8265's wlan0.
  - 2027-01-02, open, needs the rover: shown so far on arcanine, 2026-11-22: installed in `auto`, the rover stayed on the home network, a request from the page reached the service (this task's text; no evidence file). The phone has not joined yet, and the confirmation of `auto` from the rover's own network has not been opened (8.7; arcanine's software, as last recorded on 2026-12-19, is older than that fix). Next step at the rover: after arcanine is updated (ask first), standing and disarmed, the network's password known (the installer sets a new one if not) and the USB cable at hand, choose the rover network on the page, join `rover` with a phone, open the page at the hotspot's address (this task's text, port 8080), choose Automatic there and read the confirmation, then choose the rover network once more and join with nothing; passes when the phone gets the page with live data, the confirmation says that the connection is cut and how to come back, the rover returns to the home network, and without a joined device it is back on the home network after 180 s.

## 6c. Restart from the page (design D8)

- [x] 6c.1 Contract: `Restart`, `CMD_RESTART` in both protos; request file and scope table in design D8.
- [x] 6c.2 Supervisor: `RESTART_SCOPES`, `parse_restart_request`, `Policy.request` (refusals, no try used), `restart.request` taken by supervisor.py; tests.
- [x] 6c.3 rover_monitor: command `rover/cmd/restart` with its refusals (`restart_request.cpp`), `hold` parsed from the state file; tests.
- [x] 6c.4 Control Center: gate, gateway type and topic, Restart card with confirm step (`restart.js`), the rover's answer as a toast, fixture with the gate's answer; mirror bridge carries `rover/cmd/restart`.
- [x] 6c.6 Page restarts reset systemd's start rate limit (`reset-failed`) of the units they start, right before the start; the supervisor's own actions keep the limit. From the rover on 2026-12-17 15:10: a navigation restart hit rover-nav2's start limit and left Nav2 down. Tests.
- [x] 6c.7 The map is kept over a restart and new after power-on, the old one backed up (`slam_map.sh`, design D8 "The map over a restart"); tests.
- [ ] 6c.8 Seen on the rover: a restart of mapping keeps the map and joins it, a power-on starts a new one. Seen on bulbasaur 2026-12-20 (disarmed, standing): the first start after the update moved the old map to `.rtabmap/previous/` and began a new one; a restart of mapping asked through the supervisor kept the map (1 place before, 2 after). Open: joining the kept map (the rover has to drive for that) and a real power-on.
  - 2026-12-28, read from bulbasaur's journal and files (nothing was run or changed on the rover): a real power-on seen. The boot before ends at 2026-12-26 21:22:38 without a shutdown line (the power was cut); today's boot began at 10:42 with a clock that had to be restored. At 10:43:17 the map script wrote "new map (first start since power-on)" and "the old map is now .../.rtabmap/previous/rover_20261226_173655.db" (58 MB, the map of 12-26), and RTAB-Map opened `rover.db` with 0 MB; `slam_map.state` reads `started=new`. Bulbasaur runs 208fa2d (seven files compared by hash). Open now: joining the kept map after a restart of mapping (the rover has to move for that), and arcanine. Evidence `artifacts/ai/open-tasks-sim/bulba2/2a_boots.txt`, `2b_map.txt`, `2c_shutdown.txt`, `2d_slam_database_lines.txt`, `1_source.txt` (not in git).
  - 2026-12-29, read on bulbasaur around its update to 4d62646 (the update stops and starts the whole stack; disarmed, standing). Three more power-ons since the note above, each began a new map and kept the old one: `previous/rover_20261228_183513.db`, `previous/rover_20261228_205154.db`, and today at 09:25:33 "new map (first start since power-on)". The update's start of the stack at 10:03:36, without a power-off in between, kept the map: "the map is kept", `slam_map.state` `started=kept`, `rover.db` grown from 0.45 to 2.15 MB, `previous/` with the same five files before and after. (On 2026-12-20 the first start after an update began a new map; that update brought the map script itself, which would explain it: a hypothesis, not checked.) Open as before: joining the kept map (the rover has to move), and arcanine. Evidence `artifacts/ai/open-tasks-sim/bulba3/0_before.txt`, `4_after.txt` (not in git).
  - 2027-01-02, open, needs the rover: shown so far on bulbasaur: a power-on starts a new map and keeps the old one (2026-12-28, 12-29), a restart of mapping keeps the map (12-20, 12-29; the notes above name the evidence files). Missing: the restarted mapping joining the kept map, and arcanine. Next step at the rover: arcanine, updated (ask first), standing and disarmed in a lit room: push it by hand over about 2 m and back, restart mapping from the page, push it over the same stretch again (no arming, no drive); passes when the journal says "the map is kept" after the restart and the map database holds a loop closure between a place from before the restart and one from after it. The page does not show this map (it draws Nav2's local costmap only), so the journal and a copy of the database are read.
- [ ] 6c.5 Tried on the rover, disarmed: each scope from the page (cameras, mapping, navigation), a refusal while armed, the readiness strip during the restart.
  - 2026-12-29, tried on bulbasaur (the Nano, on the bench, standing, no battery connected, running `main` 4d62646), disarmed at every reading. The page is the rover's own, reached through an SSH tunnel; a headless browser made each click, and every request but the one command was held back. One trial per scope:
    - Navigation: accepted ("The rover restarts navigation. The page shows it while it runs."); only `rover-nav2` restarted; the strip said "Navigation: The rover is restarting ..." from 3 s to 121 s after the click; everything as before the restart after 125 s (the page promises 300 s); the map file untouched.
    - Mapping: accepted; `rover-slam` and `rover-nav2` restarted and no other unit; the strip said "Map: The rover is restarting ..." from 2 s to 99 s; as before after 158 s (promised 420 s); "the map is kept", the same file.
    - Cameras: accepted ("The rover restarts both cameras, and with them the map and navigation. ..."); `rover-t265`, `rover-d435i`, `rover-slam` and `rover-nav2` restarted and no other unit, the tracking camera active again 48 s after the click; the strip said "Tracking camera: The rover is restarting ..." from 2 s to 181 s, and the Restart card "The rover is restarting a part right now. Wait until it is done." (screenshot looked at: `bulbasaur_2/cam/page/04_first_not_ready.png`); as before after 182 s (promised 480 s); the map kept.
    - Seen beside it: "The tracking camera does not answer" came and went on the strip during all three restarts and after them (seen before on both rovers, 2026-12-19, cause open). The tool does not click while the strip shows a fault, so the camera restart needed a second round and there a second start. Inside the settle time after the camera restart the supervisor's state file once read "acting ... (asked from the page)" although nothing was restarted: its rule shows the last action while its part is not good inside that time (`supervisor_policy.py`, `_state`).
    - Not tried: a refusal while armed (arming was not asked for). Arcanine: not tested. Stays open.
    Evidence `artifacts/ai/open-tasks-sim/wp9/` (not in git): `bulbasaur_1/verdicts_2.txt` (navigation, mapping; made again after a repair of the evaluation tool, which had stopped at a unit without a main process), `bulbasaur_2/verdicts.txt` (cameras), the procedure and the verdict rules in `runs.md`.
  - 2027-01-02, open, needs the rover: shown so far on bulbasaur, 2026-12-29: each scope accepted, only its units restarted, the strip showed it (the note above; `artifacts/ai/open-tasks-sim/wp9/`). Missing: the refusal while armed, and arcanine. Next step at the rover (arming: ask first): arcanine, updated, restart navigation, mapping and cameras from the page one after the other while disarmed, then arm with the wheels off the ground; passes when each restart is accepted and done within the time the page promises (5, 7 and 8 minutes), and when, armed, the three buttons are greyed with "Disarm before restarting ..." and no unit restarts.

## 6d. Colour exposure and gain from the page (design D9)

- [x] 6d.1 Contract: `ColorExposure` in `CamStatus`, `SetCameraExposure`, `CMD_SET_CAMERA_EXPOSURE` in both protos; settings file in design D9.
- [x] 6d.2 realsense_camera_node: limits from the camera (capped at one frame period), range check in the parameter callback, gain 0 applied, settings file read at start; tests (`color_exposure.hpp`).
- [x] 6d.3 rover_monitor: reads the driver's parameters for the health message, command `rover/cmd/camera_exposure` with its refusals (`camera_exposure.cpp`), settings file written; tests.
- [x] 6d.4 Control Center: gate, gateway type and topic, exposure fields on the Cameras card (`camera_exposure.js`), the rover's answer as a toast, fixture with the gate's answer; mirror bridge carries `rover/cmd/camera_exposure`.
- [ ] 6d.5 Tried on the rover, disarmed: the D435i's reported range and limits, a change from the page in a dim room (brightness on the card follows), a refusal while armed, a restart of the cameras keeps the setting.
  - 2026-12-29, tried on bulbasaur (as under 6c.5; its depth camera is a D435), disarmed, two rounds:
    - The reported range and limits: the card says "Exposure in 0.1 ms steps. Exposure 1 to 333 (0.1 ms to 33.3 ms), gain 0 to 128."; the driver reports exposure 1 to 10000 and gain 0 to 128, of which the page may set exposure 1 to 333 (one frame period at 30 fps).
    - A change from the page, exposure 80 to 160, gain 32 untouched: accepted ("Colour camera set: exposure 16.0 ms (160), gain 32. Kept until the rover is switched off."); the card showed the new pair 0.6 s after the click; the settings file held it. The brightness on the card followed: median 11.4 to 52.7 of 255 in the first round (a dim picture: our night recordings had 63 to 67), 44.7 to 73.2 in the second.
    - A restart of the cameras from the page keeps the setting: after the driver came back the card showed 160 and 32 in all 123 samples, and the driver logged that it took them from the settings file.
    - Put back to 80 and 32 from the page both times. Left on the rover: the settings file `/dev/shm/rover_units/d435i_color_exposure` with 80 and 32, the driver's own start values (there was no file before the first change; the page cannot remove it; it is gone at the next power-off).
    - Not tried: a refusal while armed. Arcanine (a D435i): not tested. Stays open.
    Evidence `artifacts/ai/open-tasks-sim/wp9/` (not in git): `bulbasaur_1/verdicts_2.txt`, `bulbasaur_2/verdicts.txt`.
  - 2027-01-02, open, needs the rover: shown so far on bulbasaur (a D435), 2026-12-29: the range, a change that the brightness follows, the setting kept over a camera restart (the note above; `artifacts/ai/open-tasks-sim/wp9/`). Missing: arcanine's D435i, and the refusal while armed. Next step at the rover (arming: ask first): arcanine, updated, disarmed in a dim room: read the range on the Cameras card, raise the exposure, restart the cameras, set the values back, then arm with the wheels off the ground; passes when the card shows a range for exposure and gain, its brightness rises with the change, the values are still there after the restart, and, armed, the fields are greyed with "Disarm before changing the camera exposure ...".

## 7. Verification

- [x] 7.1 Build and unit tests in the dev container (`px4_bringup`, `rover_monitor`, `realsense_camera_bringup`), Control Center and supervisor tests on the host.
- [x] 7.2 Rover, disarmed: deploy, reboot the Xavier, the drive mode is selected with no click, the page shows the verdict and its reasons.
- [x] 7.3 Rover, disarmed: supervisor in dry-run on a healthy stack (no action), then active with an injected software fault (frozen monitor) and its recovery.
- [x] 7.4 Control Center on the TX1 updated; page checked with screenshots.
- [x] 7.5 Rover-hosted Control Center tried on the rover (install, switch, both pages live, commands answered). The rover's own Wi-Fi network is not tried yet (needs a name and password).
      2027-01-01: 6b.6 records the network service installed on the rover in `auto` since
      (2026-11-22); switching to the rover's own network with a phone is still open there.

- [x] 7.6 Whole-system power cycle (2026-11-22 22:20, rover switched off and on, TX1 rebooted): every unit came up by itself; RoverManual registered in External Mode 1 again and was selected on the first try about 2 min after power-on; Nav2 active about 6 min 15 s after power-on (later than 15 Nov because SLAM and Nav2 wait for odometry and a map); D435i 11.8/13.2 Hz to a subscriber, T265 188/27 Hz, /scan 13 Hz, SLAM 0 errors; verdict CHECK with only Battery and Lighting; supervisor no action; network service stayed on PangMi; rover-hosted Control Center and mirror back; TX1 back on its cable about 1 min after its reboot.

## 8. Wrap-up

- [x] 8.1 Spec deltas under `specs/`, `openspec validate`.
      2026-12-28: deltas for the ten capabilities of the proposal and for `command-system` (its
      arm rule and topic list were changed by this change), 65 requirements, written from the
      code at 6c0b227 with one code reference each (`artifacts/ai/open-tasks-sim/wp5/`, not in
      git); `openspec validate add-appliance-mode --strict` passes. The deltas say what is
      built; what the rover tasks above have not shown yet (5.6, 6.3, 6b.6, 6c.5, 6c.8, 6d.5)
      is specified all the same. Not specified, because not built: the rover's own Wi-Fi
      beside the joined one (it replaces it on the same card), and the page naming the rover's
      network before a switch.
      2026-12-29: an independent review compared all 65 requirements with the code by reading
      (only address patterns were tried, in a shell): 14 have a finding, 17 findings in all
      (`artifacts/ai/open-tasks-sim/review_appliance_specs/findings.md`, not in git). Each was
      read again at the cited lines. In 13 requirements 14 sentences were corrected to the code
      and one was added (a request for `auto` on the rover's own network); in a 14th (page
      addresses) the refusal now excepts 10.43.0.1, which the same requirement lists as a
      default. Where the code falls short, the requirement stands and the gap is open: 8.4 to
      8.7. No code was changed. `openspec validate add-appliance-mode --strict` passes.
- [ ] 8.2 Operator manual and developer reference updated.
  - 2027-01-02, open, not for the rover: the operator manual is a shared document that could not be opened on 2027-01-02 (the document service refused the read). The text for it is written and waits for the owner to paste it in, or to share the document: `artifacts/ai/all-open-0102/wp10/manual_additions.md` (not in git).
- [x] 8.3 Commits per part, pushed (parts 2-5; part 6 stays local until tried on the rover).
      2027-01-01: nothing is local any more, part 6 included: all of it is on `origin/main`.
- [x] 8.4 FINDING (review of the spec deltas, 2026-12-29): armed while the rover looks for known networks, its own network does not always come back at once. The armed check (`scripts/rover_units/network_mode_policy.py:1046`) is reached only while no nmcli command runs (line 640), and a running command is not cut short (`scripts/rover_units/network_mode.py:524-531`). Case: mode `auto`, the search is connecting a known network (`nmcli --wait` up to 30 s plus 5 s, lines 133, 135 and 1208-1214) when the vehicle is armed: the return waits up to about 35 s; if the connection succeeds, the rover stays on the known network, because a connected station (line 1030) is looked at before armed. The requirement "Looking for known networks from the rover's own network" says that the rover's own network SHALL come back at once when the vehicle is armed during the search. Read from the code; not fixed; not tried on a rover.
      2027-01-01: fixed. Arming during the search cuts a running `nmcli` command short and starts
      the rover's own network, and the armed check comes before the look at a connected station
      (`network_mode_policy.py` `_armed_in_search`, `network_mode.py` `Executor.start`). Three tests
      in `scripts/rover_units/tests/` failed before, among them
      `test_armed_during_a_search_cuts_a_running_connection_attempt_short`. Not covered, because the
      requirement names the search: arming in the 90 s after an operator's own request for `auto` or
      `home`. Not tried on a rover.
- [x] 8.5 FINDING (review of the spec deltas, 2026-12-29): the installer accepts addresses that mean every interface. `scripts/install_rover_control_center.sh:499-502` refuses only `0.0.0.0`, `::`, `[::]` and anything with `*`. Case: `--page-hosts=::0`, `0:0:0:0:0:0:0:0` or `000.0.0.0` passes `is_ipv4` / `is_ipv6` (lines 236-241) and belongs to no interface (lines 505-509), so the page would listen on every network the rover joins; it can arm the rover and has no login. The requirement "Page addresses on the rover" says that the installer SHALL refuse an address that means every interface. The review tried the patterns and the address lookup in a shell, not the installer; not fixed; not tried on a rover.
      2027-01-01: fixed. The installer refuses the address that means every interface in each
      spelling the checks list (`is_every_address`: zeros in any grouping, IPv4 inside IPv6 with
      the zeros after `ffff` in any grouping, with brackets or a zone). Checks in
      `scripts/tests/rover_cc/test_installers.sh`. Known limit: an address that an
      interface holds, written in another spelling (an IPv6 address written out in full, an IPv4
      address with leading zeros), is not matched to its interface and passes; it takes a
      deliberately unusual spelling. Not tried on a rover.
- [x] 8.6 FINDING (review of the spec deltas, 2026-12-29): the installer refuses its own default address while the rover's own network is up. `wlan0` then holds 10.43.0.1, the default list contains it (`scripts/install_rover_control_center.sh:492`), and lines 505-509 refuse every address on `wl*`, `en*` or `eth*`, 10.43.0.1 included. Case: the installer run without `--page-hosts` over the rover's own Wi-Fi stops with "a network the rover joins". The requirement "Page addresses on the rover" has 10.43.0.1 in the default list and, since this review, excepts it from the refusal. Read from the code; not fixed; not tried on a rover.
      2027-01-01: fixed. 10.43.0.1 is accepted while `wlan0` holds it; every other address on `wl*`,
      `en*` or `eth*` is refused as before. Check in `scripts/tests/rover_cc/test_installers.sh`.
      Not tried on a rover.
- [x] 8.7 FINDING (review of the spec deltas, 2026-12-29): the page's confirmation for `auto` from the rover's own network is wrong. `control_center/ui/src/network.js:115-118` says "No interruption expected: the rover keeps its own network while a device is joined", but a request for `auto` stops that network at once (`scripts/rover_units/network_mode_policy.py:841-853`), also with a device joined. Case: mode `rover`, disarmed, a phone on the rover's own Wi-Fi, the operator chooses Automatic: the phone loses the page, E-STOP included, without a warning and without being told where to open it again. The requirement "Network card" says that the confirmation SHALL say so when the change cuts the connection, and how to reach the page afterwards. Read from the code; not fixed; not tried on a rover.
      2027-01-01: fixed. The confirmation says that the connection is cut and how to come back, with
      and without a joined device (`network.js`, `REJOIN_ROVER`). The test in
      `control_center/ui/test/network.test.js` asserts the text; the old test that expected "no
      interruption" is removed, because it asserted what the requirement forbids. The page bundle
      `control_center/ui/dist` is rebuilt and holds the new text; the page loads from it, the
      confirmation itself was not opened. Not tried on a rover.

## Follow-up (needs the operator at the rover, not in this change)

- Refuse the RC arm switch through a PX4 arming check fed by the readiness verdict.
- Throttle stick: remap, or refuse arming in Manual unless the throttle reads stop.
- Readiness line on the flight controller's display.
- Arming test on the stand with the new gate.

## Found during verification (2026-11-22)

- After the Xavier-only reboot RoverManual registered as External Mode 2
  (nav_state 24) although the previous run unregistered cleanly; the RC mode
  switch's middle position selects External Mode 1. The automatic selection
  uses the mode's own id, so the rover still reached RoverManual.
- The readiness refusal during STARTING lists every part still starting,
  including map and navigation, which do not block.
- TOO_DARK has no hysteresis; a room near the threshold would flip.
- The T265 IMU check in cam_probe means "a publisher exists", not "data
  flows", so the supervisor's "no IMU data" row rarely triggers. On
  2026-12-17 the T265 stopped sending odometry with its IMU publisher still
  there and the row stayed quiet; the "no odometry" row (5.5) covers that
  case, from the monitor's odometry flag (data within 0.5 s), not the IMU's.
  Corrected 2026-12-19 (fix/t265-imu-liveness): the IMU check now means messages arrived within imu_timeout_ms (2500 ms), so the row fires on a T265 that stops sending.
- A dead dev container is not restarted by the supervisor
  (rover-container is a oneshot unit).
- Mode node stopped while the PX4 link is down (rover-px4-bringup Requires
  rover-xrce, so a supervisor restart of the link stops it): it cannot
  unregister, PX4 keeps the slot, and the next registration moves to a new
  slot. A PX4 reboot clears this. Follow-up: keep the mode node across link
  restarts, and re-register when PX4 rebooted.
- A shell command that never finishes (listener -n 50 on a silent topic) was
  followed by PX4 going silent on XRCE and USB MAVLink (likely cause, not
  proven). Only use commands that finish on the Cube.
- Rover Wi-Fi network: the Intel 8265 (iwlwifi, firmware 36.77d01142.0,
  kernel 5.10.120-tegra) advertises one station plus one access point on two
  channels, but refused to bring the access point interface up next to the
  connected station ("Could not set interface ap0 flags (UP): Device or
  resource busy", no kernel message). Options: the rover's own network only
  when no known network is in range (access point on wlan0, no concurrency
  needed), or a USB Wi-Fi adapter for the rover's network.
- The rover also knows the open network "aohostels FREE Wifi" (autoconnect
  yes): in `auto` it counts as home when it connects, even if it blocks access
  to the rover. Suggested to the user: turn its autoconnect off.
- Mode `home` never starts the rover network by itself: if the home network
  disappears in that mode, only the USB cable or a keyboard gets in.
