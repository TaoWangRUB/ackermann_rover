#!/usr/bin/env bash
# Start a driving simulator session: the simulated rover with the real motion
# chain (PX4 SITL), viewed and driven from the Control Center web page.
#
# Usage (from host, dev container running):
#   ./scripts/start_sim_session.sh                       # hall course, headless
#   ./scripts/start_sim_session.sh --start goal_bays     # another place of the course
#   ./scripts/start_sim_session.sh --course none         # plain warehouse world
#   ./scripts/start_sim_session.sh --course src/course_map/config/courses/hall.yaml
#   ./scripts/start_sim_session.sh --course-markers on --lane-markings false # course position from markers only
#   ./scripts/start_sim_session.sh --gui                 # with the Gazebo window
#   ./scripts/start_sim_session.sh --rover-speed         # the real rover's speeds
#   ./scripts/start_sim_session.sh --course race_original --race-speed 5   # race profile, 5 m/s
#   ./scripts/start_sim_session.sh --drive-mode manual   # RoverManual, the rover's open-loop mode
#   ./scripts/start_sim_session.sh --lane-borrow         # pass a blocked lane through the oncoming one
#   ./scripts/start_sim_session.sh --lane-borrow --no-oncoming-traffic   # the course has no oncoming traffic
#   ./scripts/start_sim_session.sh --domain 79           # another ROS domain
#   ./scripts/start_sim_session.sh --publisher-config /workspace/path/to/publisher.yaml
#                                                        # rover_monitor publishes to another broker
#   ./scripts/stop_sim_session.sh [--domain N]           # stops it again
#
# Options:
#   --publisher-config FILE
#                       rover_monitor's publisher configuration, as a path inside the
#                       dev container (/workspace/...). Default:
#                       /workspace/src/rover_monitor/config/publisher.localhost.yaml,
#                       which publishes to the MQTT broker on this machine (port 1883:
#                       the laptop's Control Center, which a real rover reaches too).
#                       A proof run of the multi-rover Control Center gives a file for
#                       a private broker on another port. With a Control Center that
#                       lists several rovers, set CC_URL to its page and CC_ROVER to
#                       the id this simulator has there: the waits below then read
#                       /api/status?rover=<id>.
#   --course NAME|PATH  course of course_map (name in course_map/config/courses
#                       or a file inside this repository); none = the plain
#                       warehouse world without course. Default: hall.
#   --start PLACE       place of the course the rover starts at (default: the
#                       course's sim.start). Ignored with --course none.
#   --lane-markings true|false
#                       with a course that has painted lines: correct the
#                       course position with the lines the camera sees
#                       (robot_bringup lane_markings, default true); false =
#                       without them: with --course-markers on from the markers
#                       alone, else the position is never confirmed. Ignored
#                       with --course none.
#   --marker-survey-error SIGMA[,SEED]
#                       TEST SETTING (needs --course-markers on): the localiser gets every known marker
#                       position shifted by a normal error of SIGMA m per axis
#                       (fixed by SEED) while the world keeps the true markers
#                       (robot_bringup course_marker_survey_error). Default off.
#   --markers-first-only
#                       TEST SETTING (needs --course-markers on, and lane markings): only the first
#                       marker fit counts; after it odometry and painted lines
#                       alone carry the course position (robot_bringup
#                       course_markers_first_only). Default off.
#   --sim-odom-drift SCALE,YAW_DEG_PER_M
#                       TEST SETTING: the simulated T265 odometry drifts like
#                       a VIO, too long by SCALE along the path and turning
#                       YAW_DEG_PER_M more per metre driven, for TF, Nav2,
#                       RTAB-Map and PX4 alike (robot_bringup sim_odom_drift).
#                       Default off (exact odometry).
#   --rtabmap-detection-rate HZ
#                       RTAB-Map's Rtabmap/DetectionRate, set through the session's extra
#                       RTAB-Map parameter file. Default: the launch file's 1 Hz; a race
#                       session (--race-speed) uses 12 Hz unless this option is given (at
#                       10 m/s a marker pair is in view over 0.8 m of track, one RTAB-Map
#                       update per second misses it; measured in
#                       log/scenario_checks/drift_cause/). RTAB-Map takes a camera frame
#                       only if its stamp is at least 1/rate after the last one it took,
#                       and the simulated camera's frames are 0.033 s apart: 12 gives every
#                       third frame (0.099 s, about 10 updates per simulated second); 10
#                       skipped the third frame and gave every fourth (7.2 per second,
#                       log/scenario_checks/stop_ramp/extras_B.txt). The option overrides it.
#   --rtabmap-db NAME   RTAB-Map uses a kept database, /workspace/.rtabmap/kept/NAME.db in
#                       the container (the main checkout's .rtabmap/kept/ on the host), in
#                       place of the session's throwaway one. Nothing wipes or moves that
#                       folder. Mapping (the default) needs a NAME that does not exist yet: a
#                       kept database is never wiped or mapped over, a new map gets a new name.
#   --rtabmap-localization
#                       RTAB-Map localizes in the kept database (robot_bringup
#                       localization:=true, Mem/IncrementalMemory false) and maps nothing.
#                       Needs --rtabmap-db with a NAME that exists. RTAB-Map writes its last
#                       position and its statistics into the file, no new nodes: use a copy
#                       where the file has to stay byte for byte as it is.
#   --lane-controller frenet|mppi
#                       controller of the lane goals (robot_bringup
#                       lane_controller): frenet (default; FollowLane: Frenet
#                       planner + pure pursuit, with a tight goal checker) or
#                       mppi (MPPI as for free space). Free-space goals keep
#                       MPPI. Ignored with --course none (no lanes).
#   --lane-borrow       the frenet lane controller may pass a box that blocks
#                       its lane through the oncoming lane, only as far as
#                       needed, where the course allows it (robot_bringup
#                       lane_borrow:=true; not in junction zones, not on a
#                       path's last metre). Default off: it stops before the
#                       box. Needs a course and --lane-controller frenet.
#   --no-oncoming-traffic  with --lane-borrow: the operator states that the
#                       course has no oncoming traffic (robot_bringup
#                       oncoming_traffic:=false, FollowLane
#                       borrow_oncoming_speed_mps 0). Default: oncoming traffic
#                       possible, a pass starts only where the oncoming lane is
#                       seen clear far enough for traffic at 0.5 m/s, which
#                       the hall course never allows (the rover waits instead).
#   --bay-parking      a goal in a bay of the course's lane map is parked in
#                       that bay: the lanes to the bay's hand-over pose, then a
#                       small geometric path into it with Regulated Pure Pursuit
#                       (robot_bringup bay_parking:=true; openspec change
#                       add-bay-parking). Default off. Needs a course and
#                       --lane-controller frenet and --drive-mode speed_rate.
#   --controller-log-level debug|info|warn|error|fatal
#                       log level of Nav2's controller server alone, which
#                       FollowLane logs through (robot_bringup
#                       controller_log_level); for a diagnosis: FollowLane's
#                       re-plan lines (corridor, candidates, refused moves out)
#                       are DEBUG. Default: as the rest of Nav2 (info).
#                       In session.env as CONTROLLER_LOG_LEVEL.
#   --course-start markers|place:NAME|pose:X,Y,YAW_DEG|remembered|auto
#                       where the first course position comes from
#                       (robot_bringup course_start). Default: the place the
#                       rover starts at (--start), or with --course-markers on
#                       the markers. A place or pose is unconfirmed until the
#                       painted lines back it; remembered = the pose file of the
#                       last run; markers needs --course-markers on.
#   --course-markers on|off
#                       off: no marker detection at all, the lines alone; on:
#                       the course's fiducial markers too (robot_bringup
#                       course_markers). Default off; on with --race-speed,
#                       whose laps correct the position along the lane with
#                       marker pairs.
#   --marker-plates on|off
#                       off: the generated world has no marker plates (robot_bringup
#                       course_marker_plates:=false), so that RTAB-Map cannot recognise their
#                       patterns; needs --course-markers off. Default on: the plates stand in
#                       the world whether the markers are in use or not.
#   --course-pose-file PATH
#                       remembered position, a path in the container
#                       (robot_bringup course_pose_file; default with
#                       remembered/auto: ~/.ros/course_map/<course>.pose.yaml).
#   --start-pose-error ALONG,ACROSS,YAW_DEG
#                       TEST SETTING: the start position is off by this, as
#                       for a rover put down carelessly (robot_bringup
#                       course_start_error). Default off.
#   --lane-frame-dump PATH
#                       DIAGNOSIS: lane_marking_localizer appends every frame
#                       (points, prior, uncertainty, result) to PATH in the
#                       container (robot_bringup lane_frame_dump). Default off.
#   --gui               Gazebo with its window (default: headless, the
#                       Control Center is the view).
#   --rover-speed       the real rover's speeds instead of the simulator's
#                       speed profile (see Speed below).
#   --race-wheels       SIMULATOR ONLY (openspec change add-race-track): the
#                       wheel range of start_px4_sitl.sh --race-wheels (12.5 m/s
#                       at full throttle, PX4 RO_SPEED_LIM 10.5) and the
#                       model's wheel joint limit raised to match. The lane
#                       speed profile stays the one chosen. Not with
#                       --rover-speed.
#   --race-speed V      SIMULATOR ONLY (openspec change add-race-track): the race
#                       speed profile, lane goals up to V m/s (0 < V <= 10;
#                       ackermann_nav2_bringup config/nav2_params_sim_race.yaml
#                       with its max_speed_mps set to V, 3.0 m/s^2 along and
#                       sideways), with --race-wheels, the lane fits at 15 Hz
#                       (robot_bringup lane_fit_rate_hz) and Rover Speed Rate's
#                       yaw-rate clamp at 2.2 rad/s and its limit on how fast the speed
#                       setpoint falls, 6.0 m/s^2 on /clock time (px4_bringup
#                       speed_rate_params:=config/sim_race_speed_rate.yaml); the marker
#                       fit rests only on near and fresh markers (within 5.0 m of the rover, first
#                       seen within 5.0 m of driving) and gives the position only (robot_bringup
#                       marker_fit_radius_m), the course filter allows for 0.053 m per sqrt(m) of
#                       odometry drift along the lane (1 % over the 28 m between marker pairs;
#                       robot_bringup course_sigma_along_m_per_sqrt_m), the lane poses' covariance
#                       is taken without the matcher's 0.5 m position prior (robot_bringup
#                       course_lane_prior_sigma_xy_m) and RTAB-Map detects at
#                       12 Hz (see --rtabmap-detection-rate).
#                       SPEED_PROFILE=race and MAX_SPEED_MPS=V in session.env.
#                       No stop for obstacles at this speed (see the profile's
#                       header). Not with --rover-speed; speed_rate only.
#                       A course with an offline race line (<course>_race_line.csv beside its
#                       yaml, tools/raceline_map.py) is then driven along that line: the route
#                       graph's nodes lie on it (robot_bringup course_race_line:=true) and
#                       the frenet controller samples sideways round it (FollowLane.race_sampling,
#                       race_half_room_m 0.126 in nav2_params_sim_race.yaml). RACE_LINE=true|false
#                       in session.env.
#   --race-combined-accel true|false
#                       with --race-speed: FollowLane.race_combined_accel of the session's copy
#                       of nav2_params_sim_race.yaml (the friction circle in the race speed
#                       profiles; the file has false). For A/B runs. Needs a race line.
#   --race-samples FILE with a race line: FILE (a path in the container) gets the candidates of
#                       every 5th plan (FollowLane.race_samples_file).
#   --spawn X,Y,YAW_DEG with --course none: where the rover is put in the
#                       warehouse (world frame; default 0,0,0). The warehouse
#                       is 30 x 50 m inside; 5,-23.5,90 faces 47 m of floor.
#                       With a course only together with --start none: a pose
#                       in the Gazebo world that is no place of the course (the
#                       start position then comes from --course-start alone).
#   --drive-mode speed_rate|manual
#                       PX4 drive mode (px4_bringup mode_type; see Drive mode
#                       below). speed_rate (default): PX4's Rover Speed Rate,
#                       the stack sends a body speed and a yaw rate and PX4
#                       closes both loops. manual: RoverManual, the rover's
#                       boot mode, open loop (throttle and a steering angle).
#   --monitor-speed-only auto|true|false
#                       the collision monitor's steering adapter (robot_bringup and
#                       ackermann_nav2_bringup monitor_speed_only). auto (default):
#                       as on the rover, the adapter with --drive-mode manual, none
#                       with speed_rate. false with manual is for a comparison only:
#                       no adapter, so the monitor scales the steering command
#                       together with the speed (the chain before openspec change
#                       fix-collision-monitor-steering). true needs manual. In
#                       session.env as MONITOR_SPEED_ONLY, only when not auto.
#   --domain N          ROS domain of the session (default 78).
#   --timeout S         longest wait per stage in seconds (default 300).
#
# Stages, each started only when the one before is ready (it waits for data,
# not for a fixed time), with the wall time of each printed at the end:
#   1. MicroXRCE-DDS agent (scripts/start_microxrce_agent.sh, UDP 8888)
#   2. Simulation: robot_bringup with Gazebo (headless unless --gui), the
#      course, RTAB-Map and Nav2. Ready when the rover's IMU in Gazebo
#      carries data and Gazebo answers a service call.
#   3. rover_monitor with telemetry to the MQTT broker on this machine, so
#      the Control Center shows the rover while the rest comes up. Ready when
#      /monitor/health carries data and the page's /api/status is fresh.
#   4. PX4 SITL (scripts/start_px4_sitl.sh --reversible-drive, and
#      --fast-wheels unless --rover-speed), attached to
#      the running Gazebo. Ready when PX4's vehicle status reaches ROS.
#   5. px4_bringup: the drive mode (--drive-mode) + VO bridge. Ready when the
#      mode is announced, odometry reaches PX4 and the Control Center shows
#      PX4 connected.
#   6. RTAB-Map publishing, Nav2 active: its lifecycle manager reports all its
#      nodes up ("Managed nodes are active" in sim.log) and bt_navigator is
#      active. An aborted bringup fails the start at once with the manager's own
#      error lines (the manager does not try again, nor does this script).
#   7. The nodes a drive needs are in the ROS graph. A node whose process
#      runs but which is not in the graph is named with its pid; the start
#      then fails (restart the session; nothing restarts by itself).
#
# The ROS waits of a stage run as one call of scripts/lib/session_wait.py in
# the container: one ROS node for all of them, not a ros2 command line call
# per check. Once ready, the start writes the options it was started with
# (SPEED_PROFILE=sim, rover or race, MAX_SPEED_MPS, LANE_BORROW, ONCOMING_TRAFFIC and BAY_PARKING=true or false, DRIVE_MODE=speed_rate
# or manual and CONTROLLER_LOG_LEVEL, empty unless given, among them) to
# ${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/session.env on the host and
# /tmp/sim_session_<domain>/session.env in the container (run_scenario.sh and
# the scenario runner read it; stop_sim_session.sh removes the host's).
# Who started the session (claude:$CLAUDE_CODE_SESSION_ID or user) is written
# to the state directory's file owner before stage 1, and to session.env as
# STARTED_BY (scripts/sim_doctor.sh reports it).
#
# Drive mode (--drive-mode; user's rule of 2026-12-11: tuning and scenario
# validation run in PX4's speed and rate mode):
#   speed_rate (default): px4_bringup mode_type:=speed_rate, PX4's Rover Speed
#     Rate. /cmd_vel linear.x is the body speed and angular.z the yaw rate; PX4
#     closes the speed loop (feed-forward through RO_MAX_THR_SPEED + PID on its
#     own speed estimate) and the yaw-rate loop (feed-forward
#     atan(yaw rate x wheel base / speed) x RO_YAW_RATE_CORR + PID). Nav2 gets
#     drive_mode:=speed_rate (robot_bringup -> ackermann_nav2_bringup): FollowLane
#     sends a yaw rate and the collision monitor, without the steering adapter,
#     keeps the commanded curvature when it slows; rover_monitor follows the
#     mode "Rover Speed Rate" and reads angular.z as a yaw rate.
#   manual: px4_bringup mode_type:=manual, RoverManual, what the rover boots
#     into (scripts/systemd/units): open loop, throttle = speed / full-throttle
#     speed and a steering angle per unit of angular.z whatever the speed; Nav2,
#     the monitor and the steering adapter as on the rover.
# Both: reversible ESC (reversible_drive:=true: Nav2 may reverse, prefers
# forward), the drive mode selects itself while disarmed in Hold
# (auto_activate:=true), never arms.
#
# Speed: the simulator drives the lanes at up to 2.0 m/s (0.30 m/s at least
# while moving, 3.0 m/s^2 speeding up and braking, 1.0 m/s^2 across):
# robot_bringup nav2_speed_params:=ackermann_nav2_bringup
# config/nav2_params_sim_speed.yaml, start_px4_sitl.sh --fast-wheels (3.85 m/s
# at full throttle, which PX4's RO_MAX_THR_SPEED follows) and, in manual
# mode only, px4_bringup drive_calibration:=config/sim_drive_calibration.yaml
# (RoverManual's own full-throttle speed). --rover-speed leaves them out: the
# real rover's values (lanes at 0.30 m/s, 1.155 m/s at full throttle), as
# before. Free-space goals (MPPI) keep 0.5 m/s either way. --race-speed V replaces
# the 2 m/s profile by the race profile (see the option); without it no race
# value is set anywhere.
#
# Isolation: every process runs with ROS_DOMAIN_ID=<domain>,
# ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST and no ROS_STATIC_PEERS (the laptop
# normally peers with the real rover), Gazebo and PX4 in their own gz
# partition (sim_session_<domain>) bound to the loopback address
# (GZ_IP=127.0.0.1, so a Wi-Fi roam cannot cut Gazebo's transport). Each
# process carries SIM_SESSION=sim_session_<domain> in its environment;
# stop_sim_session.sh stops exactly those. The RTAB-Map database is a
# throwaway file in the container (/tmp/sim_session_<domain>/rtabmap.db,
# new each start) unless --rtabmap-db names a kept one; .rtabmap/rover.db is not used.
#
# The panes run in the tmux session sim_session_<domain> (tmux attach -t
# sim_session_78; PX4's pxh> shell is in window px4). Logs and stage times:
# ${XDG_RUNTIME_DIR:-/tmp}/sim_session_<domain>/ on the host, new each start
# except its scenarios/ folder (results of run_scenario.sh, kept).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/lib/dc.sh"
source "${SCRIPT_DIR}/lib/nav2_manager.sh"

COURSE="hall"
START_PLACE=""
LANE_MARKINGS="true"
SURVEY_ERROR=""
ODOM_DRIFT=""
RTABMAP_DETECTION_RATE=""
# RTAB-Map's database: empty = the session's throwaway file; a name = the kept database
# ${RTABMAP_KEPT_DIR}/<name>.db (--rtabmap-db), mapped into once or localized in
# (--rtabmap-localization). Both written to session.env.
RTABMAP_DB_NAME=""
RTABMAP_LOCALIZATION="false"
RTABMAP_KEPT_DIR="/workspace/.rtabmap/kept"
RTABMAP_LAUNCH_ARGS="localization:=false delete_db_on_start:=false"
# Marker plates in the generated world (--marker-plates): "on" (default) or "off".
MARKER_PLATES="on"
LANE_CONTROLLER="frenet"
# Speed profile (see Speed in the header): "sim" = the simulator's (default), "rover" = the
# real rover's (--rover-speed), "race" = the simulator's race profile (--race-speed V). Written
# to session.env so that a scenario can say which speed its limits are for.
SPEED_PROFILE="sim"
# Lane borrowing of the frenet lane controller (--lane-borrow): "false" (default) or "true".
# Written to session.env so that a scenario can say whether it needs it.
LANE_BORROW="false"
# Oncoming traffic with lane borrowing (--no-oncoming-traffic: "false"): "true" (default) or
# "false". Written to session.env so that a scenario can say which it assumes.
ONCOMING_TRAFFIC="true"
# Bay parking (--bay-parking): "false" (default) or "true". Written to session.env.
BAY_PARKING="false"
# Log level of the controller server alone (--controller-log-level): empty = as the rest of Nav2.
CONTROLLER_LOG_LEVEL=""
# PX4 drive mode (--drive-mode, see Drive mode in the header): "speed_rate" (default) or "manual".
# Written to session.env so that every scenario result names it.
DRIVE_MODE="speed_rate"
# The collision monitor's steering adapter (--monitor-speed-only): "auto" (default, nothing is
# passed: nav2_bringup's own rule), "true" or "false". Written to session.env unless auto.
MONITOR_SPEED_ONLY="auto"
# rover_monitor's publisher configuration (--publisher-config), a path in the dev container.
PUBLISHER_CONFIG="/workspace/src/rover_monitor/config/publisher.localhost.yaml"
MARKERS_FIRST_ONLY="false"
COURSE_START=""
COURSE_MARKERS=""   # --course-markers on|off; empty = off, with --race-speed on (set below)
COURSE_POSE_FILE=""
START_POSE_ERROR=""
LANE_FRAME_DUMP=""
GUI="false"
RACE_WHEELS="false"
# --race-speed V: the race profile's top speed (m/s); empty = no race profile.
RACE_SPEED=""
# --race-samples FILE (container path): the race sampling planner's candidates (race profile with a
# race line only). RACE_LINE: "true" when the session drives the course's offline race line.
RACE_SAMPLES=""
RACE_COMBINED_ACCEL=""   # --race-combined-accel true|false; empty = as in the race file
RACE_LINE="false"
RACE_LINE_FILE=""
SPAWN=""
DOMAIN="78"
STAGE_TIMEOUT="300"

need_value() { [[ $# -ge 2 && -n "$2" ]] || { echo "ERROR: $1 needs a value" >&2; exit 2; }; }
while [[ $# -gt 0 ]]; do
    case "$1" in
        --course)    need_value "$@"; COURSE="$2"; shift 2 ;;
        --course=*)  COURSE="${1#--course=}"; shift ;;
        --start)     need_value "$@"; START_PLACE="$2"; shift 2 ;;
        --start=*)   START_PLACE="${1#--start=}"; shift ;;
        --lane-markings)   need_value "$@"; LANE_MARKINGS="$2"; shift 2 ;;
        --lane-markings=*) LANE_MARKINGS="${1#--lane-markings=}"; shift ;;
        --marker-survey-error)   need_value "$@"; SURVEY_ERROR="$2"; shift 2 ;;
        --marker-survey-error=*) SURVEY_ERROR="${1#--marker-survey-error=}"; shift ;;
        --markers-first-only) MARKERS_FIRST_ONLY="true"; shift ;;
        --sim-odom-drift)   need_value "$@"; ODOM_DRIFT="$2"; shift 2 ;;
        --sim-odom-drift=*) ODOM_DRIFT="${1#--sim-odom-drift=}"; shift ;;
        --rtabmap-detection-rate)   need_value "$@"; RTABMAP_DETECTION_RATE="$2"; shift 2 ;;
        --rtabmap-detection-rate=*) RTABMAP_DETECTION_RATE="${1#--rtabmap-detection-rate=}"; shift ;;
        --rtabmap-db)   need_value "$@"; RTABMAP_DB_NAME="$2"; shift 2 ;;
        --rtabmap-db=*) RTABMAP_DB_NAME="${1#--rtabmap-db=}"
                        [[ -n "${RTABMAP_DB_NAME}" ]] || need_value --rtabmap-db; shift ;;
        --rtabmap-localization) RTABMAP_LOCALIZATION="true"; shift ;;
        --marker-plates)   need_value "$@"; MARKER_PLATES="$2"; shift 2 ;;
        --marker-plates=*) MARKER_PLATES="${1#--marker-plates=}"; shift ;;
        --lane-controller)   need_value "$@"; LANE_CONTROLLER="$2"; shift 2 ;;
        --lane-controller=*) LANE_CONTROLLER="${1#--lane-controller=}"; shift ;;
        --course-start)   need_value "$@"; COURSE_START="$2"; shift 2 ;;
        --course-start=*) COURSE_START="${1#--course-start=}"; shift ;;
        --course-markers)   need_value "$@"; COURSE_MARKERS="$2"; shift 2 ;;
        --course-markers=*) COURSE_MARKERS="${1#--course-markers=}"; shift ;;
        --course-pose-file)   need_value "$@"; COURSE_POSE_FILE="$2"; shift 2 ;;
        --course-pose-file=*) COURSE_POSE_FILE="${1#--course-pose-file=}"; shift ;;
        --start-pose-error)   need_value "$@"; START_POSE_ERROR="$2"; shift 2 ;;
        --start-pose-error=*) START_POSE_ERROR="${1#--start-pose-error=}"; shift ;;
        --lane-frame-dump)   need_value "$@"; LANE_FRAME_DUMP="$2"; shift 2 ;;
        --lane-frame-dump=*) LANE_FRAME_DUMP="${1#--lane-frame-dump=}"; shift ;;
        --gui)       GUI="true"; shift ;;
        --rover-speed) SPEED_PROFILE="rover"; shift ;;
        --race-wheels) RACE_WHEELS="true"; shift ;;
        --race-speed)   need_value "$@"; RACE_SPEED="$2"; shift 2 ;;
        --race-speed=*) RACE_SPEED="${1#--race-speed=}"; shift ;;
        --race-samples) need_value "$@"; RACE_SAMPLES="$2"; shift 2 ;;
        --race-combined-accel) need_value "$@"; RACE_COMBINED_ACCEL="$2"; shift 2 ;;
        --spawn)     need_value "$@"; SPAWN="$2"; shift 2 ;;
        --spawn=*)   SPAWN="${1#--spawn=}"; shift ;;
        --lane-borrow) LANE_BORROW="true"; shift ;;
        --no-oncoming-traffic) ONCOMING_TRAFFIC="false"; shift ;;
        --bay-parking) BAY_PARKING="true"; shift ;;
        --controller-log-level)   need_value "$@"; CONTROLLER_LOG_LEVEL="$2"; shift 2 ;;
        --controller-log-level=*) CONTROLLER_LOG_LEVEL="${1#--controller-log-level=}"; shift ;;
        --publisher-config)   need_value "$@"; PUBLISHER_CONFIG="$2"; shift 2 ;;
        --publisher-config=*) PUBLISHER_CONFIG="${1#--publisher-config=}"; shift ;;
        --drive-mode)   need_value "$@"; DRIVE_MODE="$2"; shift 2 ;;
        --drive-mode=*) DRIVE_MODE="${1#--drive-mode=}"; shift ;;
        --monitor-speed-only)   need_value "$@"; MONITOR_SPEED_ONLY="$2"; shift 2 ;;
        --monitor-speed-only=*) MONITOR_SPEED_ONLY="${1#--monitor-speed-only=}"; shift ;;
        --domain)    need_value "$@"; DOMAIN="$2"; shift 2 ;;
        --domain=*)  DOMAIN="${1#--domain=}"; shift ;;
        --timeout)   need_value "$@"; STAGE_TIMEOUT="$2"; shift 2 ;;
        --timeout=*) STAGE_TIMEOUT="${1#--timeout=}"; shift ;;
        -h|--help)   sed -n '2,/^set /{ /^#/s/^# \?//p }' "$0"; exit 0 ;;
        *) echo "Unknown argument: $1 (see --help)" >&2; exit 2 ;;
    esac
done
[[ "${DOMAIN}" =~ ^[0-9]+$ && "${DOMAIN}" -le 232 ]] || { echo "ERROR: --domain must be 0..232" >&2; exit 2; }
[[ "${PUBLISHER_CONFIG}" =~ ^/workspace/[A-Za-z0-9_./-]+\.yaml$ ]] \
    || { echo "ERROR: --publisher-config must be a .yaml path inside the container, under /workspace/, got '${PUBLISHER_CONFIG}'" >&2; exit 2; }
[[ "${DOMAIN}" != "0" ]] || { echo "ERROR: domain 0 is the real rover's; pick another" >&2; exit 2; }
[[ "${STAGE_TIMEOUT}" =~ ^[0-9]+$ ]] || { echo "ERROR: --timeout must be seconds" >&2; exit 2; }
[[ "${LANE_MARKINGS}" == "true" || "${LANE_MARKINGS}" == "false" ]] \
    || { echo "ERROR: --lane-markings must be true or false" >&2; exit 2; }
[[ -z "${SURVEY_ERROR}" || "${SURVEY_ERROR}" =~ ^[0-9]*\.?[0-9]+(,[0-9]+)?$ ]] \
    || { echo "ERROR: --marker-survey-error must be SIGMA[,SEED], e.g. 0.03,7" >&2; exit 2; }
[[ -z "${ODOM_DRIFT}" || "${ODOM_DRIFT}" =~ ^[0-9]*\.?[0-9]+,-?[0-9]*\.?[0-9]+$ ]] \
    || { echo "ERROR: --sim-odom-drift must be SCALE,YAW_DEG_PER_M, e.g. 1.02,0.3" >&2; exit 2; }
[[ -z "${RTABMAP_DETECTION_RATE}" || "${RTABMAP_DETECTION_RATE}" =~ ^[0-9]*\.?[0-9]+$ ]] \
    || { echo "ERROR: --rtabmap-detection-rate must be a number in Hz, e.g. 15" >&2; exit 2; }
# A name, not a path: a kept database lies in its own folder, which no default wipes or moves
# (.rtabmap/rover.db is wiped by start_ros2_nodes.sh and moved by rover_units/slam_map.sh).
[[ -z "${RTABMAP_DB_NAME}" || "${RTABMAP_DB_NAME}" =~ ^[A-Za-z0-9][A-Za-z0-9_-]*$ ]] \
    || { echo "ERROR: --rtabmap-db is a name (letters, digits, _ and -) of a database in ${RTABMAP_KEPT_DIR}/, not '${RTABMAP_DB_NAME}'" >&2; exit 2; }
[[ "${RTABMAP_LOCALIZATION}" != "true" || -n "${RTABMAP_DB_NAME}" ]] \
    || { echo "ERROR: --rtabmap-localization needs --rtabmap-db NAME: the session's own database is new and empty, there is nothing to localize in" >&2; exit 2; }
[[ "${LANE_CONTROLLER}" == "mppi" || "${LANE_CONTROLLER}" == "frenet" ]] \
    || { echo "ERROR: --lane-controller must be mppi or frenet" >&2; exit 2; }
NUM='-?[0-9]*\.?[0-9]+'
[[ -z "${COURSE_START}" || "${COURSE_START}" =~ ^(markers|remembered|auto|place:[A-Za-z0-9_]+|pose:${NUM},${NUM},${NUM})$ ]] \
    || { echo "ERROR: --course-start must be markers, place:NAME, pose:X,Y,YAW_DEG, remembered or auto" >&2; exit 2; }
if [[ -z "${COURSE_MARKERS}" ]]; then
    COURSE_MARKERS="off"
    [[ -z "${RACE_SPEED}" ]] || COURSE_MARKERS="on"
fi
[[ "${COURSE_MARKERS}" == "on" || "${COURSE_MARKERS}" == "off" ]] \
    || { echo "ERROR: --course-markers must be on or off" >&2; exit 2; }
if [[ "${COURSE_MARKERS}" == "off" ]]; then
    [[ "${COURSE_START}" != "markers" ]] \
        || { echo "ERROR: --course-start markers needs --course-markers on" >&2; exit 2; }
    [[ "${MARKERS_FIRST_ONLY}" != "true" ]] \
        || { echo "ERROR: --markers-first-only needs --course-markers on" >&2; exit 2; }
    [[ -z "${SURVEY_ERROR}" ]] \
        || { echo "ERROR: --marker-survey-error needs --course-markers on" >&2; exit 2; }
fi
[[ "${MARKER_PLATES}" == "on" || "${MARKER_PLATES}" == "off" ]] \
    || { echo "ERROR: --marker-plates must be on or off" >&2; exit 2; }
if [[ "${MARKER_PLATES}" == "off" ]]; then
    [[ "${COURSE_MARKERS}" == "off" ]] \
        || { echo "ERROR: --marker-plates off takes the markers out of the world; not with --course-markers on (also implied by --race-speed)" >&2; exit 2; }
    [[ "${COURSE}" != "none" && -n "${COURSE}" ]] \
        || { echo "ERROR: --marker-plates off needs a course; not with --course none" >&2; exit 2; }
fi
[[ "${DRIVE_MODE}" == "speed_rate" || "${DRIVE_MODE}" == "manual" ]] \
    || { echo "ERROR: --drive-mode must be speed_rate or manual" >&2; exit 2; }
[[ "${MONITOR_SPEED_ONLY}" =~ ^(auto|true|false)$ ]] \
    || { echo "ERROR: --monitor-speed-only must be auto, true or false; not '${MONITOR_SPEED_ONLY}'" >&2; exit 2; }
# As nav2_bringup.launch.py (resolve_monitor_speed_only) refuses it, but before anything starts.
[[ "${MONITOR_SPEED_ONLY}" != "true" || "${DRIVE_MODE}" == "manual" ]] \
    || { echo "ERROR: --monitor-speed-only true needs --drive-mode manual; not ${DRIVE_MODE}: angular.z is a yaw rate there, and the steering adapter would keep it while the monitor lowers the speed" >&2; exit 2; }
if [[ "${LANE_BORROW}" == "true" ]]; then
    [[ "${COURSE}" != "none" && -n "${COURSE}" ]] \
        || { echo "ERROR: --lane-borrow needs a course with lanes; not with --course none" >&2; exit 2; }
    [[ "${LANE_CONTROLLER}" == "frenet" ]] \
        || { echo "ERROR: --lane-borrow is a mode of the frenet lane controller; not with --lane-controller ${LANE_CONTROLLER}" >&2; exit 2; }
fi
[[ "${ONCOMING_TRAFFIC}" == "true" || "${LANE_BORROW}" == "true" ]] \
    || { echo "ERROR: --no-oncoming-traffic is a setting of lane borrowing; give --lane-borrow too" >&2; exit 2; }
if [[ "${BAY_PARKING}" == "true" ]]; then
    [[ "${COURSE}" != "none" && -n "${COURSE}" ]] \
        || { echo "ERROR: --bay-parking needs a course with lanes; not with --course none" >&2; exit 2; }
    [[ "${LANE_CONTROLLER}" == "frenet" ]] \
        || { echo "ERROR: --bay-parking needs --lane-controller frenet; not ${LANE_CONTROLLER}" >&2; exit 2; }
    [[ "${DRIVE_MODE}" == "speed_rate" ]] \
        || { echo "ERROR: --bay-parking needs --drive-mode speed_rate; not ${DRIVE_MODE}" >&2; exit 2; }
fi
[[ -z "${CONTROLLER_LOG_LEVEL}" || "${CONTROLLER_LOG_LEVEL}" =~ ^(debug|info|warn|error|fatal)$ ]] \
    || { echo "ERROR: --controller-log-level must be debug, info, warn, error or fatal; not ${CONTROLLER_LOG_LEVEL}" >&2; exit 2; }
[[ -z "${START_POSE_ERROR}" || "${START_POSE_ERROR}" =~ ^${NUM},${NUM},${NUM}$ ]] \
    || { echo "ERROR: --start-pose-error must be ALONG,ACROSS,YAW_DEG, e.g. 0.10,0.08,8" >&2; exit 2; }
if [[ -n "${RACE_SPEED}" ]]; then
    [[ "${RACE_SPEED}" =~ ^[0-9]*\.?[0-9]+$ ]] && awk -v v="${RACE_SPEED}" 'BEGIN{exit !(v > 0 && v <= 10)}' \
        || { echo "ERROR: --race-speed must be a speed in m/s above 0 and at most 10, e.g. 5" >&2; exit 2; }
    [[ "${SPEED_PROFILE}" != "rover" ]] \
        || { echo "ERROR: --race-speed is the simulator's race profile; not with --rover-speed" >&2; exit 2; }
    SPEED_PROFILE="race"
    RACE_WHEELS="true"
fi
[[ -z "${RACE_SPEED}" || "${LANE_BORROW}" != "true" ]] \
    || { echo "ERROR: --race-speed drives the race line; not with --lane-borrow" >&2; exit 2; }
[[ -z "${RACE_COMBINED_ACCEL}" || "${RACE_COMBINED_ACCEL}" == "true" || "${RACE_COMBINED_ACCEL}" == "false" ]] \
    || { echo "ERROR: --race-combined-accel is true or false" >&2; exit 2; }
[[ -z "${RACE_COMBINED_ACCEL}" || -n "${RACE_SPEED}" ]] \
    || { echo "ERROR: --race-combined-accel needs --race-speed" >&2; exit 2; }
[[ -z "${RACE_SAMPLES}" || "${COURSE}" != "none" ]] \
    || { echo "ERROR: --race-samples needs a course with a race line; not --course none" >&2; exit 2; }
[[ -z "${RACE_COMBINED_ACCEL}" || "${COURSE}" != "none" ]] \
    || { echo "ERROR: --race-combined-accel needs a course with a race line; not --course none" >&2; exit 2; }
[[ "${RACE_WHEELS}" != "true" || "${SPEED_PROFILE}" != "rover" ]] \
    || { echo "ERROR: --race-wheels is a simulator speed setting; not with --rover-speed" >&2; exit 2; }
# RoverManual scales throttle by sim_drive_calibration.yaml (3.85 m/s at full
# throttle); under race wheels full throttle is 12.5 m/s, so manual would drive
# about 3.25 times the asked speed.
[[ "${RACE_WHEELS}" != "true" || "${DRIVE_MODE}" == "speed_rate" ]] \
    || { echo "ERROR: --race-wheels needs --drive-mode speed_rate; not ${DRIVE_MODE}" >&2; exit 2; }
if [[ -n "${SPAWN}" ]]; then
    [[ "${SPAWN}" =~ ^${NUM},${NUM},${NUM}$ ]] \
        || { echo "ERROR: --spawn must be X,Y,YAW_DEG, e.g. 5,-23.5,90" >&2; exit 2; }
    [[ "${COURSE}" == "none" || "${START_PLACE}" == "none" ]] \
        || { echo "ERROR: --spawn is for --course none or --start none (a course has its own start places: --start)" >&2; exit 2; }
fi

NAME="sim_session_${DOMAIN}"
STATE_DIR="${XDG_RUNTIME_DIR:-/tmp}/${NAME}"
CT_DIR="/tmp/${NAME}"                 # in the container: RTAB-Map DB + params
CC_URL="${CC_URL:-http://localhost:8080}"
# A Control Center that lists several rovers answers /api/status only for one of
# them: CC_ROVER is this simulator's id there. Unset (default): the URL as before.
CC_ROVER="${CC_ROVER:-}"
CC_ROVER_QS="${CC_ROVER:+?rover=${CC_ROVER}}"
WORLD="warehouse"                     # Gazebo world name (the hall keeps it too)
IMU_TOPIC="/world/${WORLD}/model/ackermann/link/base_link/sensor/imu_sensor/imu"
AGENT_PORT=8888

# Exec only: compose `up` is never called here, so the host-side Tailscale
# resolution of dc.sh (which needs tailscale0 up) is not needed.
export ROS_DDS_MODE=local

# Environment of every process of the session (dc.sh passes it to each
# `dcomp exec`, including those of the start_*.sh scripts).
SESSION_ENV="SIM_SESSION=${NAME} ROS_DOMAIN_ID=${DOMAIN} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS= GZ_PARTITION=${NAME} GZ_IP=127.0.0.1"
# Fast DDS profile of simulator sessions: a shared-memory segment that holds a camera image
# (config/fastdds_sim_session.xml says why; the rover does not use it). Fast DDS only logs an
# error for a profile file it cannot read and goes on with its defaults, so check here that the
# file is there (not that its content is valid).
# The nodes read it at /workspace, which is the main checkout also when this runs in a worktree.
SESSION_PROFILE="config/fastdds_sim_session.xml"
SESSION_PROFILE_ROOT="$(dc_worktree_main)"
SESSION_PROFILE_ROOT="${SESSION_PROFILE_ROOT:-${PROJECT_DIR}}"
[[ -r "${SESSION_PROFILE_ROOT}/${SESSION_PROFILE}" && -s "${SESSION_PROFILE_ROOT}/${SESSION_PROFILE}" ]] \
    || { echo "ERROR: ${SESSION_PROFILE_ROOT}/${SESSION_PROFILE} is missing or empty: without it the session's nodes lose camera images" >&2; exit 1; }
SESSION_ENV+=" FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/${SESSION_PROFILE} FASTDDS_DEFAULT_PROFILES_FILE=/workspace/${SESSION_PROFILE}"
if [[ "${GUI}" == "true" ]]; then
    SESSION_ENV+=" DISPLAY=${DISPLAY:-:0}"
fi
export DC_EXEC_ENV="${SESSION_ENV}"

ROS_PREFIX='export CUDA_HOME=/usr/local/cuda CUDA_PATH=/usr/local/cuda; source /opt/ros/${ROS_DISTRO}/setup.bash; source /workspace/install/setup.bash;'

# ── helpers ────────────────────────────────────────────────────────────
T0=$(date +%s)
STAGE_T0=${T0}
STAGE_LINES=()
log()  { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"; }
fail() {
    log "FAILED: $*"
    # Show the end of the log the message names, if any.
    local f
    f=$(grep -o "${STATE_DIR}/[a-z_0-9]*\.log" <<< "$*" | head -1) || true
    if [[ -n "${f}" && -f "${f}" ]]; then
        echo "--- last lines of ${f}:"
        sed 's/\x1b\[[0-9;]*m//g' "${f}" | tail -15
    fi
    echo ""
    echo "The session is left as it is for a look (tmux attach -t ${NAME}; logs in ${STATE_DIR})."
    echo "Stop it with: ./scripts/stop_sim_session.sh --domain ${DOMAIN}"
    exit 1
}
stage_done() {
    local now; now=$(date +%s)
    local line
    line=$(printf '%-34s %4ds (at +%ds)' "$1" "$((now - STAGE_T0))" "$((now - T0))")
    STAGE_LINES+=("${line}")
    echo "${line}" >> "${STATE_DIR}/stages.txt"
    log "READY: $1 ($((now - STAGE_T0)) s)"
    STAGE_T0=${now}
}
# Run a command in the container with the session environment.
in_ct() {
    dcomp exec -T ackermann_slam bash -c "${ROS_PREFIX} $1" 2>>"${STATE_DIR}/checks.log"
}
# Start a tmux window running a stage. $1 window name, then either
# `--script <repo script> [args]` (run with the session environment) or
# `--ct '<command in the container>'`. The pane's output goes to a log too.
new_window() {
    local win="$1" kind="$2"; shift 2
    local script="${STATE_DIR}/${win}.sh"
    {
        echo '#!/usr/bin/env bash'
        echo "cd $(printf '%q' "${PROJECT_DIR}")"
        echo "export DC_EXEC_ENV=$(printf '%q' "${SESSION_ENV}")"
        if [[ "${kind}" == "--script" ]]; then
            printf '%q ' "$@"; echo
        else
            echo 'source scripts/lib/dc.sh'
            echo 'export ROS_DDS_MODE=local'
            echo "dcomp exec ackermann_slam bash -c $(printf '%q' "${ROS_PREFIX} $1")"
        fi
        echo "echo; echo '[${win} exited]'; sleep infinity"
    } > "${script}"
    chmod +x "${script}"
    tmux new-window -d -t "${NAME}:" -n "${win}" "${script}"
    tmux pipe-pane -t "${NAME}:${win}" -o "cat >> '${STATE_DIR}/${win}.log'"
}
# Wait for parts of the session with scripts/lib/session_wait.py: one ROS
# node in the container does all waits of a stage (a ros2 command line call
# per check would be a DDS participant joining and leaving each time).
# $1 timeout in seconds for all steps together, then one triple per step:
#   STEP     a session_wait.py step (topic:, lifecycle:, text:, tf:, nodes:)
#   LABEL    logged as "waiting for LABEL ..." when the step starts (empty:
#            no line)
#   FAILURE  the failure text if the step does not pass; the helper's FAIL,
#            MISSING and NODES lines are logged first. Empty: not fatal,
#            return 1 (the helper's lines are in checks.log only).
# Leaves the text steps' matches in ROS_WAIT_MATCH and the nodes a nodes:
# step did not find in ROS_WAIT_MISSING.
ROS_WAIT_MATCH=()
ROS_WAIT_MISSING=""
ros_wait() {
    local timeout="$1"; shift
    local steps=() labels=() failures=() said=() cmd line i=0
    while (( $# >= 3 )); do
        steps+=("$1"); labels+=("$2"); failures+=("$3"); shift 3
    done
    cmd="python3 -u /workspace/scripts/lib/session_wait.py --timeout ${timeout}"
    for line in "${steps[@]}"; do cmd+=" $(printf '%q' "${line}")"; done
    ROS_WAIT_MATCH=()
    ROS_WAIT_MISSING=""
    [[ -z "${labels[0]}" ]] || log "waiting for ${labels[0]} ..."
    while IFS= read -r line; do
        echo "${line}" >> "${STATE_DIR}/checks.log"
        case "${line}" in
            "OK "*)
                i=$((i + 1))
                if (( i < ${#steps[@]} )) && [[ -n "${labels[i]}" ]]; then
                    log "waiting for ${labels[i]} ..."
                fi ;;
            "MATCH "*)   ROS_WAIT_MATCH+=("${line#MATCH }") ;;
            "MISSING "*) ROS_WAIT_MISSING="${line#MISSING }"; said+=("${line}") ;;
            "FAIL "*|"NODES "*) said+=("${line}") ;;
        esac
    done < <(in_ct "${cmd}")
    (( i < ${#steps[@]} )) || return 0
    [[ -n "${failures[i]}" ]] || return 1
    if (( ${#said[@]} )); then
        for line in "${said[@]}"; do log "  ${line}"; done
    else
        log "  session_wait.py gave no answer (see ${STATE_DIR}/checks.log)"
    fi
    fail "${failures[i]}"
}
# PIDs of the session's processes (environment marker; the container shares
# the host's process list), as stop_sim_session.sh finds them.
session_pids() {
    # grep exits 2 for the environ files of other users' processes: not an error here.
    { grep -lsz -x "SIM_SESSION=${NAME}" /proc/[0-9]*/environ 2>/dev/null || true; } \
        | sed -n 's|^/proc/\([0-9]*\)/environ$|\1|p' | sort -n
}
# PID of the session's simulation launch (ros2 launch robot_bringup); its
# course files are in the container's /tmp/course_map-<uid>/<pid>-*/.
launch_pid() {
    local pid
    for pid in $(session_pids); do
        if tr '\0' ' ' < "/proc/${pid}/cmdline" 2>/dev/null \
                | grep -Eq '^[^ ]*python3 [^ ]*/ros2 launch robot_bringup '; then
            echo "${pid}"
            return 0
        fi
    done
    return 1
}
# For each node name: "NODE PID" with the pid of the session's process that
# runs it, or "NODE -" when none runs. launch_ros starts a named node with
# __node:=<name>; others are found by their program; the costmaps run in the
# controller and planner servers, telemetry_publisher in monitor_container.
node_pids() {
    python3 - "${NAME}" "$@" <<'EOF'
import os
import sys

session, nodes = sys.argv[1], sys.argv[2:]
HOSTED_BY = {'local_costmap': 'controller_server', 'global_costmap': 'planner_server',
             'telemetry_publisher': 'monitor_container'}
PROGRAM = {'ros_gz_bridge': 'parameter_bridge'}
marker = ('SIM_SESSION=' + session).encode()
procs = []
for p in sorted((d for d in os.listdir('/proc') if d.isdigit()), key=int):
    try:
        with open(f'/proc/{p}/environ', 'rb') as f:
            if marker not in f.read().split(b'\0'):
                continue
        with open(f'/proc/{p}/stat', 'rb') as f:
            if f.read().rsplit(b')', 1)[1].split()[0] in (b'Z', b'X'):
                continue
        with open(f'/proc/{p}/cmdline', 'rb') as f:
            argv = [a.decode(errors='replace') for a in f.read().split(b'\0') if a]
    except (OSError, IndexError):
        continue
    procs.append((p, argv))
for node in nodes:
    carrier = HOSTED_BY.get(node.rsplit('/', 1)[-1], node.rsplit('/', 1)[-1])
    program = PROGRAM.get(carrier, carrier)
    pid = next((p for p, argv in procs if f'__node:={carrier}' in argv), None) or \
        next((p for p, argv in procs if any(os.path.basename(a) == program for a in argv[:2])), None)
    print(node, pid or '-')
EOF
}

# ── preconditions ──────────────────────────────────────────────────────
if ! dcomp ps --services --filter status=running 2>/dev/null | grep -qx ackermann_slam; then
    echo "ERROR: the dev container (compose service ackermann_slam) is not running." >&2
    echo "       Start it first (ROS_DDS_MODE=local is enough for the simulation)." >&2
    exit 1
fi
if tmux has-session -t "${NAME}" 2>/dev/null; then
    echo "ERROR: tmux session ${NAME} exists: a session on domain ${DOMAIN} is running." >&2
    echo "       Stop it first: ./scripts/stop_sim_session.sh --domain ${DOMAIN}" >&2
    exit 1
fi
# grep exits 2 for the environ files of other users' processes even when it
# found matches, so its output is tested, not its status.
if [[ -n "$(grep -lsz -x "SIM_SESSION=${NAME}" /proc/[0-9]*/environ 2>/dev/null || true)" ]]; then
    echo "ERROR: processes of ${NAME} are still running. Stop them first:" >&2
    echo "       ./scripts/stop_sim_session.sh --domain ${DOMAIN}" >&2
    exit 1
fi
if ss -Hlun "sport = :${AGENT_PORT}" | grep -q .; then
    echo "ERROR: UDP port ${AGENT_PORT} is taken (another MicroXRCE agent?). PX4 SITL needs it." >&2
    exit 1
fi
if pgrep -x px4 >/dev/null; then
    echo "ERROR: a PX4 SITL (px4) is already running on this machine; one at a time." >&2
    exit 1
fi

# Course argument: a name, a file inside the repository, or none.
COURSE_ARGS=""
COURSE_LABEL="none (plain ${WORLD} world)"
if [[ "${COURSE}" != "none" && -n "${COURSE}" ]]; then
    if [[ "${COURSE}" == */* || -f "${COURSE}" ]]; then
        host_path="$(realpath -e "${COURSE}" 2>/dev/null)" \
            || { echo "ERROR: course file ${COURSE} not found" >&2; exit 2; }
        [[ "${host_path}" == "${PROJECT_DIR}/"* ]] \
            || { echo "ERROR: the course file must be inside ${PROJECT_DIR} (the container sees only that)" >&2; exit 2; }
        COURSE_ARG="/workspace/${host_path#"${PROJECT_DIR}/"}"
    else
        COURSE_ARG="${COURSE}"
    fi
    COURSE_ARGS="course:=${COURSE_ARG} lane_markings:=${LANE_MARKINGS}"
    COURSE_LABEL="${COURSE_ARG}"
    if [[ -n "${START_PLACE}" ]]; then
        COURSE_ARGS+=" start:=${START_PLACE}"
        COURSE_LABEL+=" (start: ${START_PLACE})"
    else
        COURSE_LABEL+=" (start: the course's own)"
    fi
    COURSE_LABEL+=", lane markings ${LANE_MARKINGS}"
    # Race profile on a course that has an offline race line (<course>_race_line.csv beside its
    # yaml): the route runs along the line and the controller samples round it. SIMULATOR ONLY.
    if [[ -n "${RACE_SPEED}" ]]; then
        if [[ "${COURSE}" == */* || -f "${COURSE}" ]]; then
            host_race="${host_path%.yaml}_race_line.csv"
        else
            host_race="${PROJECT_DIR}/src/course_map/config/courses/${COURSE%.yaml}_race_line.csv"
        fi
        if [[ -f "${host_race}" ]]; then
            RACE_LINE="true"
            RACE_LINE_FILE="/workspace/${host_race#"${PROJECT_DIR}/"}"
            COURSE_ARGS+=" course_race_line:=true"
            COURSE_LABEL+=", race line ${RACE_LINE_FILE##*/}"
        fi
    fi
    [[ -z "${RACE_SAMPLES}" || "${RACE_LINE}" == "true" ]] \
        || { echo "ERROR: --race-samples needs --race-speed on a course with a race line (${COURSE} has none beside it)" >&2; exit 2; }
    # The record is written inside the control cycle (openspec add-race-track, task 6.6: a plan
    # that writes it takes 6 to 9 ms longer), so a lap with it is not a lap that proves something.
    [[ -z "${RACE_SAMPLES}" ]] \
        || echo "NOTE: --race-samples: the candidate record is written inside the control cycle (plans take longer). Laps of this session are for diagnosis and plots, not for a proof."
    [[ -z "${RACE_COMBINED_ACCEL}" || "${RACE_LINE}" == "true" ]] \
        || { echo "ERROR: --race-combined-accel needs --race-speed on a course with a race line (${COURSE} has none beside it)" >&2; exit 2; }
    if [[ -n "${SURVEY_ERROR}" ]]; then
        COURSE_ARGS+=" course_marker_survey_error:=${SURVEY_ERROR}"
        COURSE_LABEL+=", TEST SETTING marker survey error ${SURVEY_ERROR}"
    fi
    if [[ "${MARKERS_FIRST_ONLY}" == "true" ]]; then
        COURSE_ARGS+=" course_markers_first_only:=true"
        COURSE_LABEL+=", TEST SETTING markers: first fit only"
    fi
    if [[ -n "${COURSE_START}" ]]; then
        COURSE_ARGS+=" course_start:=${COURSE_START}"
        COURSE_LABEL+=", course start ${COURSE_START}"
    fi
    if [[ "${COURSE_MARKERS}" == "on" ]]; then
        COURSE_ARGS+=" course_markers:=true"
    else
        COURSE_ARGS+=" course_markers:=false"
    fi
    COURSE_LABEL+=", markers ${COURSE_MARKERS}"
    if [[ "${MARKER_PLATES}" == "off" ]]; then
        COURSE_ARGS+=" course_marker_plates:=false"
        COURSE_LABEL+=", no marker plates"
    fi
    if [[ -n "${COURSE_POSE_FILE}" ]]; then
        COURSE_ARGS+=" course_pose_file:=${COURSE_POSE_FILE}"
        COURSE_LABEL+=", pose file ${COURSE_POSE_FILE}"
    fi
    if [[ -n "${START_POSE_ERROR}" ]]; then
        COURSE_ARGS+=" course_start_error:=${START_POSE_ERROR}"
        COURSE_LABEL+=", TEST SETTING start pose error ${START_POSE_ERROR}"
    fi
    if [[ -n "${LANE_FRAME_DUMP}" ]]; then
        COURSE_ARGS+=" lane_frame_dump:=${LANE_FRAME_DUMP}"
        COURSE_LABEL+=", DIAGNOSIS lane frame dump ${LANE_FRAME_DUMP}"
    fi
fi

GZ_WORLD_FILE="/workspace/install/description_robot/share/description_robot/worlds/${WORLD}.sdf"

# Speed profile (see the header).
NAV2_SPEED_FILE="/workspace/install/ackermann_nav2_bringup/share/ackermann_nav2_bringup/config/nav2_params_sim_speed.yaml"
DRIVE_CALIBRATION_FILE="/workspace/install/px4_bringup/share/px4_bringup/config/sim_drive_calibration.yaml"
PX4_SITL_SPEED_ARGS=()
# Wheel joint limit of the model in rad/s (robot_bringup wheel_velocity_limit;
# the model's default is 100 rad/s = 3.85 m/s).
WHEEL_VELOCITY_LIMIT=""
# Race profile only (--race-speed): the installed race file, the copy with the step's top speed
# that the session loads (written below, into the session's folder in the container), the lane
# fit rate and Rover Speed Rate's parameter file. Empty otherwise: nothing of it is passed.
RACE_SOURCE_FILE="/workspace/install/ackermann_nav2_bringup/share/ackermann_nav2_bringup/config/nav2_params_sim_race.yaml"
RACE_SPEED_RATE_FILE=""
LANE_FIT_RATE_HZ=""
MARKER_FIT_RADIUS_M=""
COURSE_SIGMA_ALONG=""
COURSE_LANE_PRIOR_SIGMA=""
MAX_SPEED_MPS=""
if [[ "${SPEED_PROFILE}" == "race" ]]; then
    NAV2_SPEED_FILE="${CT_DIR}/nav2_params_sim_race.yaml"
    PX4_SITL_SPEED_ARGS=(--race-wheels)
    WHEEL_VELOCITY_LIMIT="400"
    RACE_SPEED_RATE_FILE="/workspace/install/px4_bringup/share/px4_bringup/config/sim_race_speed_rate.yaml"
    LANE_FIT_RATE_HZ="15"
    MARKER_FIT_RADIUS_M="5.0"
    # 1 % of scale error over the 28 m between two marker pairs of race_original, as a random walk:
    # 0.01 * sqrt(28). The node's own 0.02 states 0.03 to 0.09 m where a drift lap had 0.03 to 0.27 m
    # (openspec add-race-track, design D16).
    COURSE_SIGMA_ALONG="0.053"
    # lane_marking_localizer's prior_sigma_xy_m; taken out of the lane poses' covariance so that a
    # straight does not make the filter surer along the lane.
    COURSE_LANE_PRIOR_SIGMA="0.5"
    [[ -n "${RTABMAP_DETECTION_RATE}" ]] || RTABMAP_DETECTION_RATE="12"
    MAX_SPEED_MPS="${RACE_SPEED}"
    SPEED_LABEL="RACE profile (--race-speed, SIMULATOR ONLY): lanes up to ${RACE_SPEED} m/s, 3.0 m/s^2 along and sideways, no stop for obstacles above ~2.1 m/s; race wheels 12.5 m/s at full throttle, PX4 speed limit 10.5 m/s; lane fits 15 Hz; yaw-rate clamp 2.2 rad/s; speed fall limit 6.0 m/s^2; lane poses without the matcher's 0.5 m prior; marker fit on near and fresh markers (5.0 m), position only; drift along the lane 0.053 m/sqrt(m); RTAB-Map detection ${RTABMAP_DETECTION_RATE} Hz"
elif [[ "${SPEED_PROFILE}" == "sim" ]]; then
    PX4_SITL_SPEED_ARGS=(--fast-wheels)
    SPEED_LABEL="simulator profile: lanes up to 2.0 m/s (0.30 m/s at least), 3.85 m/s at full throttle"
    if [[ "${RACE_WHEELS}" == "true" ]]; then
        PX4_SITL_SPEED_ARGS=(--race-wheels)
        WHEEL_VELOCITY_LIMIT="400"
        SPEED_LABEL="simulator profile: lanes up to 2.0 m/s (0.30 m/s at least); RACE WHEELS 12.5 m/s at full throttle, PX4 speed limit 10.5 m/s"
    fi
else
    SPEED_LABEL="rover profile (--rover-speed): lanes 0.30 m/s, 1.155 m/s at full throttle"
fi
# Drive mode (see the header): the px4_bringup node that runs, the name it registers with PX4
# (and reports on /px4_modes/drive_mode_status, which rover_monitor's verdict follows).
if [[ "${DRIVE_MODE}" == "speed_rate" ]]; then
    MODE_NODE="/rover_speed_rate_mode"
    MODE_NAME="Rover Speed Rate"
    DRIVE_LABEL="Rover Speed Rate (--drive-mode speed_rate): speed and yaw rate, closed by PX4"
else
    MODE_NODE="/rover_manual_mode"
    MODE_NAME="RoverManual"
    DRIVE_LABEL="RoverManual (--drive-mode manual): open-loop throttle and steering, as the rover boots"
fi
if [[ "${GUI}" == "true" ]]; then
    GAZEBO_ARGS="-r ${GZ_WORLD_FILE}"
else
    GAZEBO_ARGS="-s -r ${GZ_WORLD_FILE}"
fi

# A fresh state directory; results of earlier scenario runs stay.
if [[ -d "${STATE_DIR}" ]]; then
    find "${STATE_DIR}" -mindepth 1 -maxdepth 1 ! -name scenarios -exec rm -rf {} +
fi
mkdir -p "${STATE_DIR}"
# Who started the session: a Claude session (its id) or a person.
STARTED_BY="user"
[[ -z "${CLAUDE_CODE_SESSION_ID:-}" ]] || STARTED_BY="claude:${CLAUDE_CODE_SESSION_ID}"
echo "${STARTED_BY}" > "${STATE_DIR}/owner"

# A wrong course or place would only show as a launch error in the sim pane
# and a stage timeout: check both first (same lookup as robot_bringup). The
# check also prints what session.env and stage 7 need: the course's name (its
# file name), file and start place, its roads and painted lines (they decide
# which course nodes run) and its markers.
COURSE_NAME=""
COURSE_FILE=""
COURSE_SIM_START=""
COURSE_ROADS=0
COURSE_LINES=0
COURSE_MARKER_COUNT=0
if [[ -n "${COURSE_ARGS}" ]]; then
    check=$(in_ct "python3 - '${COURSE_ARG}' '${START_PLACE}' <<'EOF'
import os, sys
from ament_index_python.packages import get_package_share_directory
from course_map.course import load_course
value, place = sys.argv[1], sys.argv[2]
path = value
if not os.path.isfile(path):
    name = value if value.endswith('.yaml') else value + '.yaml'
    path = os.path.join(get_package_share_directory('course_map'), 'config', 'courses', name)
if not os.path.isfile(path):
    print('no course file or course named ' + value); sys.exit(1)
course = load_course(path)
names = sorted(p.name for p in course.places)
if place and place != 'none' and place not in names:
    print('course %s has no place %s (places: %s)' % (course.name, place, ', '.join(names))); sys.exit(1)
lines = 0
if course.roads:
    from course_map import geometry
    lines = len(geometry.build(course).paint)
print('COURSE_NAME=' + os.path.splitext(os.path.basename(path))[0])
print('COURSE_FILE=' + os.path.realpath(path))
print('COURSE_SIM_START=' + (course.sim_start or ''))
print('COURSE_ROADS=%d' % len(course.roads))
print('COURSE_LINES=%d' % lines)
print('COURSE_MARKER_COUNT=%d' % len(course.markers))
EOF
") || { echo "ERROR: ${check:-course check failed}" >&2; exit 2; }
    while IFS='=' read -r key value; do
        case "${key}" in
            COURSE_NAME|COURSE_FILE|COURSE_SIM_START|COURSE_ROADS|COURSE_LINES|COURSE_MARKER_COUNT)
                printf -v "${key}" '%s' "${value}" ;;
        esac
    done <<< "${check}"
fi
# Markers asked for on a course that has none: the launch refuses it, in its pane.
if [[ -n "${COURSE_ARGS}" && "${COURSE_MARKERS}" == "on" ]] && (( COURSE_MARKER_COUNT == 0 )); then
    echo "ERROR: --course-markers on (also implied by --race-speed): ${COURSE} has no markers; give --course-markers off" >&2
    exit 2
fi
if [[ "${BAY_PARKING}" == "true" ]] && (( COURSE_ROADS == 0 )); then
    echo "ERROR: --bay-parking needs a course with lanes; ${COURSE} has no roads" >&2
    exit 2
fi
if [[ "${BAY_PARKING}" == "true" ]]; then
    in_ct "grep -q \"'bay_parking'\" /workspace/install/robot_bringup/share/robot_bringup/launch/robot_bringup.launch.py && test -f /workspace/install/ackermann_nav2_bringup/share/ackermann_nav2_bringup/config/nav2_params_bay_parking.yaml" \
        || { echo "ERROR: the installed robot_bringup or ackermann_nav2_bringup has no bay parking (build them)" >&2; exit 2; }
fi
if [[ "${LANE_BORROW}" == "true" ]] && (( COURSE_ROADS == 0 )); then
    echo "ERROR: --lane-borrow needs a course with lanes; ${COURSE} has no roads" >&2
    exit 2
fi
# The speed profile's files come from the install space: a build that
# predates them fails here instead of in a launch pane. The drive calibration
# is RoverManual's (manual mode only).
if [[ "${SPEED_PROFILE}" == "race" ]]; then
    in_ct "test -f '${RACE_SOURCE_FILE}' && test -f '${RACE_SPEED_RATE_FILE}' && grep -q \"'lane_fit_rate_hz'\" /workspace/install/robot_bringup/share/robot_bringup/launch/robot_bringup.launch.py && grep -q \"'marker_fit_radius_m'\" /workspace/install/robot_bringup/share/robot_bringup/launch/robot_bringup.launch.py && grep -q \"'course_sigma_along_m_per_sqrt_m'\" /workspace/install/robot_bringup/share/robot_bringup/launch/robot_bringup.launch.py && grep -q \"'course_lane_prior_sigma_xy_m'\" /workspace/install/robot_bringup/share/robot_bringup/launch/robot_bringup.launch.py && grep -q \"'speed_rate_params'\" /workspace/install/px4_bringup/share/px4_bringup/launch/px4_bringup.launch.py" \
        || { echo "ERROR: the race profile is not installed (${RACE_SOURCE_FILE}, ${RACE_SPEED_RATE_FILE}, robot_bringup lane_fit_rate_hz, marker_fit_radius_m, course_sigma_along_m_per_sqrt_m and course_lane_prior_sigma_xy_m, px4_bringup speed_rate_params: build ackermann_nav2_bringup, px4_bringup and robot_bringup)" >&2; exit 2; }
fi
if [[ "${SPEED_PROFILE}" == "sim" ]]; then
    NEEDED_FILES="test -f '${NAV2_SPEED_FILE}'"
    [[ "${DRIVE_MODE}" != "manual" ]] || NEEDED_FILES+=" && test -f '${DRIVE_CALIBRATION_FILE}'"
    in_ct "${NEEDED_FILES}" \
        || { echo "ERROR: ${NAV2_SPEED_FILE} or ${DRIVE_CALIBRATION_FILE} is not installed (build ackermann_nav2_bringup and px4_bringup, or use --rover-speed)" >&2; exit 2; }
fi
# A build that predates the drive_mode launch argument would refuse it in a launch pane.
in_ct "grep -q \"'drive_mode'\" /workspace/install/ackermann_nav2_bringup/share/ackermann_nav2_bringup/launch/nav2_bringup.launch.py && grep -q \"'drive_mode'\" /workspace/install/rover_monitor/share/rover_monitor/launch/monitor.launch.py && grep -q \"'drive_mode'\" /workspace/install/robot_bringup/share/robot_bringup/launch/robot_bringup.launch.py" \
    || { echo "ERROR: the installed robot_bringup, ackermann_nav2_bringup or rover_monitor has no drive_mode launch argument (build them)" >&2; exit 2; }
if [[ -n "${CONTROLLER_LOG_LEVEL}" ]]; then
    in_ct "grep -q \"'controller_log_level'\" /workspace/install/ackermann_nav2_bringup/share/ackermann_nav2_bringup/launch/nav2_bringup.launch.py && grep -q \"'controller_log_level'\" /workspace/install/robot_bringup/share/robot_bringup/launch/robot_bringup.launch.py" \
        || { echo "ERROR: the installed robot_bringup or ackermann_nav2_bringup has no controller_log_level launch argument (build them)" >&2; exit 2; }
fi
if [[ "${MONITOR_SPEED_ONLY}" != "auto" ]]; then
    in_ct "grep -q \"'monitor_speed_only'\" /workspace/install/ackermann_nav2_bringup/share/ackermann_nav2_bringup/launch/nav2_bringup.launch.py && grep -q \"'monitor_speed_only'\" /workspace/install/robot_bringup/share/robot_bringup/launch/robot_bringup.launch.py" \
        || { echo "ERROR: the installed robot_bringup or ackermann_nav2_bringup has no monitor_speed_only launch argument (build them)" >&2; exit 2; }
fi
# The publisher configuration is read in the container, at /workspace (the main checkout).
in_ct "test -f '${PUBLISHER_CONFIG}'" \
    || { echo "ERROR: ${PUBLISHER_CONFIG} does not exist in the dev container (it reads the main checkout at /workspace, not a worktree)" >&2; exit 2; }
# RTAB-Map's database (--rtabmap-db). Mapping into a kept one that exists would add to it or need
# a wipe: refused, before anything starts. RTABMAP_DB and RTABMAP_LAUNCH_ARGS go into the launch.
RTABMAP_DB="${CT_DIR}/rtabmap.db"
RTABMAP_DB_LABEL="container:${CT_DIR}/rtabmap.db (new each start)"
RTABMAP_DB_SIDE_FILE="true"   # false: a database to localize in without its NAME.json
if [[ -n "${RTABMAP_DB_NAME}" ]]; then
    RTABMAP_DB="${RTABMAP_KEPT_DIR}/${RTABMAP_DB_NAME}.db"
    if [[ "${RTABMAP_LOCALIZATION}" == "true" ]]; then
        in_ct "test -s '${RTABMAP_DB}'" \
            || { echo "ERROR: --rtabmap-localization: there is no kept database ${RTABMAP_DB}" >&2; exit 2; }
        RTABMAP_LAUNCH_ARGS="localization:=true delete_db_on_start:=false"
        RTABMAP_DB_LABEL="kept, localization in it: container:${RTABMAP_DB}"
        # Named in the banner, not refused: a database kept by hand has none either.
        in_ct "test -e '${RTABMAP_DB%.db}.json'" || RTABMAP_DB_SIDE_FILE="false"
    else
        in_ct "test ! -e '${RTABMAP_DB}'" \
            || { echo "ERROR: --rtabmap-db ${RTABMAP_DB_NAME}: ${RTABMAP_DB} exists already. A kept database is never wiped or mapped over: take another name for a new map, or give --rtabmap-localization to localize in it" >&2; exit 2; }
        in_ct "mkdir -p '${RTABMAP_KEPT_DIR}'" \
            || { echo "ERROR: cannot make ${RTABMAP_KEPT_DIR} in the container" >&2; exit 2; }
        RTABMAP_DB_LABEL="kept, a new map: container:${RTABMAP_DB}"
    fi
fi
# A build that predates the argument would refuse it in a launch pane.
if [[ "${MARKER_PLATES}" == "off" ]]; then
    in_ct "grep -q \"'course_marker_plates'\" /workspace/install/robot_bringup/share/robot_bringup/launch/robot_bringup.launch.py" \
        || { echo "ERROR: the installed robot_bringup has no course_marker_plates launch argument (build robot_bringup and course_map)" >&2; exit 2; }
fi
: > "${STATE_DIR}/stages.txt"

echo "Simulator session ${NAME}"
echo "  Course:        ${COURSE_LABEL}"
echo "  Gazebo:        $([[ "${GUI}" == "true" ]] && echo "with window (DISPLAY ${DISPLAY:-:0})" || echo headless)"
echo "  ROS domain:    ${DOMAIN} (localhost discovery, no static peers)"
echo "  Telemetry:     ${PUBLISHER_CONFIG##*/}$([[ -n "${CC_ROVER}" ]] && echo ", as rover ${CC_ROVER} of ${CC_URL}")"
echo "  gz partition:  ${NAME} (GZ_IP=127.0.0.1)"
echo "  Drive mode:    ${DRIVE_LABEL}"
echo "  Drive:         reversible ESC, mode selects itself while disarmed"
[[ "${MONITOR_SPEED_ONLY}" == "auto" ]] || echo "  TEST SETTING:  collision monitor's steering adapter: monitor_speed_only ${MONITOR_SPEED_ONLY} (--monitor-speed-only)"
echo "  Speed:         ${SPEED_LABEL}"
if [[ -n "${COURSE_ARGS}" ]]; then
    echo "  Sim odometry:  starts at zero where the rover is placed; PX4 gets it through the VO bridge only"
else
    echo "  Sim odometry:  Gazebo world pose; PX4 gets it through the VO bridge only"
fi
[[ -z "${ODOM_DRIFT}" ]] || echo "  TEST SETTING:  sim odometry drifts (scale, deg per metre) ${ODOM_DRIFT}"
if [[ -z "${COURSE_ARGS}" ]]; then
    echo "  Goals:         MPPI (no course, no lanes)"
elif [[ "${LANE_CONTROLLER}" == "frenet" ]]; then
    echo "  Lane goals:    frenet controller (FollowLane); free space MPPI"
    if [[ "${LANE_BORROW}" == "true" ]]; then
        echo "  Lane borrow:   on (--lane-borrow): passes a blocked lane through the oncoming lane where allowed"
        if [[ "${ONCOMING_TRAFFIC}" == "false" ]]; then
            echo "  Oncoming:      none (--no-oncoming-traffic): a pass needs no sight for traffic not seen yet"
        else
            echo "  Oncoming:      possible: a pass needs the oncoming lane seen clear far enough for 0.5 m/s"
        fi
    else
        echo "  Lane borrow:   off: stops before a box in its lane"
    fi
    if [[ "${BAY_PARKING}" == "true" ]]; then
        echo "  Bay parking:   on (--bay-parking): a goal in a bay parks in it (lanes to the hand-over pose, then Regulated Pure Pursuit)"
    else
        echo "  Bay parking:   off: a goal in a bay ends on the lane beside it"
    fi
else
    echo "  Lane goals:    MPPI (FollowPath), as free space"
fi
echo "  RTAB-Map DB:   ${RTABMAP_DB_LABEL}"
[[ "${RTABMAP_LOCALIZATION}" != "true" ]] || echo "                 RTAB-Map writes its last position and its statistics into this file: use a copy where it has to stay as it is"
[[ "${RTABMAP_DB_SIDE_FILE}" == "true" ]] || echo "                 no ${RTABMAP_DB_NAME}.json beside it: nothing says that its mapping drive was accepted (scripts/global_start/run.py writes that file); it may be the leftover of a failed mapping, a copy or a file kept by hand"
echo "  tmux session:  ${NAME}    logs: ${STATE_DIR}"
echo ""

# RTAB-Map's database (throwaway unless --rtabmap-db) and the parameter file that points to it.
RTABMAP_RATE_LINE=""
[[ -z "${RTABMAP_DETECTION_RATE}" ]] || RTABMAP_RATE_LINE="    Rtabmap/DetectionRate: \"${RTABMAP_DETECTION_RATE}\""
in_ct "rm -rf '${CT_DIR}' && mkdir -p '${CT_DIR}' && printf '%s\n' '/**:' '  ros__parameters:' '    database_path: \"${RTABMAP_DB}\"' '${RTABMAP_RATE_LINE}' > '${CT_DIR}/rtabmap_db.yaml'" \
    || fail "could not prepare ${CT_DIR} in the container"
# Race profile: the installed file with the step's top speed (FollowLane max_speed_mps and the
# velocity smoother's forward limit); every other value as installed.
if [[ "${SPEED_PROFILE}" == "race" ]]; then
    in_ct "python3 - '${RACE_SOURCE_FILE}' '${NAV2_SPEED_FILE}' '${RACE_SPEED}' '${RACE_LINE_FILE}' '${RACE_SAMPLES}' '${RACE_COMBINED_ACCEL}' <<'PYEOF'
import sys, yaml
src, dst, v = sys.argv[1], sys.argv[2], float(sys.argv[3])
race_line, samples, combined = sys.argv[4], sys.argv[5], sys.argv[6]
with open(src) as f:
    d = yaml.safe_load(f)
d['controller_server']['ros__parameters']['FollowLane']['max_speed_mps'] = v
d['velocity_smoother']['ros__parameters']['max_velocity'][0] = v
if combined:   # A/B runs of the friction circle in the race speed profiles
    d['controller_server']['ros__parameters']['FollowLane']['race_combined_accel'] = combined == 'true'
if race_line:   # sideways sampling round the course's offline race line
    fl = d['controller_server']['ros__parameters']['FollowLane']
    fl['race_sampling'] = True
    fl['race_line_file'] = race_line
    fl['race_samples_file'] = samples
with open(dst, 'w') as f:
    f.write('# Written by start_sim_session.sh --race-speed %g from %s (SIMULATOR ONLY)\n' % (v, src))
    yaml.safe_dump(d, f, sort_keys=False)
PYEOF
" || fail "could not write the race profile ${NAV2_SPEED_FILE} in the container"
fi

tmux new-session -d -s "${NAME}" -n info \
    "echo 'Simulator session ${NAME}: windows agent, sim, px4 (pxh> shell), px4_bringup, monitor.'; echo 'Stop: ./scripts/stop_sim_session.sh --domain ${DOMAIN}'; sleep infinity"

# Control Center check: fresh health (and PX4 connected when $1 = px4).
cc_health_ok() {
    curl -sf -m 3 "${CC_URL}/api/status${CC_ROVER_QS}" | python3 -c '
import json, sys
d = json.load(sys.stdin).get("health") or {}
h = d.get("data") or {}
fresh = h and not d.get("stale", True)
px4 = (h.get("px4") or {}).get("connected") if h else False
sys.exit(0 if fresh and (sys.argv[1] != "px4" or px4) else 1)
' "$1" 2>/dev/null
}
wait_cc() {
    local what="$1" label="$2" deadline=$((SECONDS + 60))
    log "waiting for the Control Center (${CC_URL}) to show ${label} ..."
    while (( SECONDS < deadline )); do
        cc_health_ok "${what}" && return 0
        sleep 1
    done
    log "WARNING: the Control Center at ${CC_URL} does not show ${label} (is it running?)"
    return 1
}

# ── 1. MicroXRCE-DDS agent ─────────────────────────────────────────────
log "Stage 1: MicroXRCE-DDS agent (UDP ${AGENT_PORT})"
new_window agent --script ./scripts/start_microxrce_agent.sh "${AGENT_PORT}"
log "waiting for the agent to listen on UDP ${AGENT_PORT} ..."
deadline=$((SECONDS + 60))
until ss -Hlun "sport = :${AGENT_PORT}" | grep -q .; do
    (( SECONDS < deadline )) || fail "MicroXRCE agent does not listen on UDP ${AGENT_PORT} (log ${STATE_DIR}/agent.log)"
    sleep 0.5
done
stage_done "1 MicroXRCE agent"

# ── 2. Simulation: Gazebo, course, RTAB-Map, Nav2 ─────────────────────
log "Stage 2: simulation (robot_bringup)"
SIM_CMD="ros2 launch robot_bringup robot_bringup.launch.py"
SIM_CMD+=" use_gazebo:=true use_sim_time:=true enable_px4_sitl:=true"
SIM_CMD+=" depth_camera:=d435i rtabmap:=true ${RTABMAP_LAUNCH_ARGS}"
SIM_CMD+=" extra_rtabmap_params_file:=${CT_DIR}/rtabmap_db.yaml"
SIM_CMD+=" rtabmap_vis_estimation_type:=1 rtabmap_vis_max_depth:=4.0 rtabmap_vis_min_inliers:=10 rtabmap_kp_detector_strategy:=6"
SIM_CMD+=" nav2:=true nav2_controller:=mppi reversible_drive:=true rviz:=false"
# The odometry origin is robot_bringup's default: with a course the T265
# odometry starts at zero where the rover is placed, as the real T265 does at
# boot. PX4 gets it only through the VO bridge (the rover model keeps
# Gazebo's own odometry away from PX4's gz_bridge), as on the rover.
SIM_CMD+=" ${COURSE_ARGS}"
SIM_CMD+=" lane_controller:=${LANE_CONTROLLER} drive_mode:=${DRIVE_MODE}"
[[ "${LANE_BORROW}" != "true" ]] || SIM_CMD+=" lane_borrow:=true"
[[ "${ONCOMING_TRAFFIC}" != "false" ]] || SIM_CMD+=" oncoming_traffic:=false"
[[ "${BAY_PARKING}" != "true" ]] || SIM_CMD+=" bay_parking:=true"
[[ -z "${CONTROLLER_LOG_LEVEL}" ]] || SIM_CMD+=" controller_log_level:=${CONTROLLER_LOG_LEVEL}"
[[ "${MONITOR_SPEED_ONLY:-auto}" == "auto" ]] || SIM_CMD+=" monitor_speed_only:=${MONITOR_SPEED_ONLY}"
[[ "${SPEED_PROFILE}" != "sim" && "${SPEED_PROFILE}" != "race" ]] || SIM_CMD+=" nav2_speed_params:=${NAV2_SPEED_FILE}"
[[ -z "${LANE_FIT_RATE_HZ}" ]] || SIM_CMD+=" lane_fit_rate_hz:=${LANE_FIT_RATE_HZ}"
[[ -z "${MARKER_FIT_RADIUS_M}" ]] || SIM_CMD+=" marker_fit_radius_m:=${MARKER_FIT_RADIUS_M}"
[[ -z "${COURSE_SIGMA_ALONG}" ]] || SIM_CMD+=" course_sigma_along_m_per_sqrt_m:=${COURSE_SIGMA_ALONG}"
[[ -z "${COURSE_LANE_PRIOR_SIGMA}" ]] || SIM_CMD+=" course_lane_prior_sigma_xy_m:=${COURSE_LANE_PRIOR_SIGMA}"
[[ -z "${ODOM_DRIFT}" ]] || SIM_CMD+=" sim_odom_drift:=${ODOM_DRIFT}"
[[ -z "${WHEEL_VELOCITY_LIMIT}" ]] || SIM_CMD+=" wheel_velocity_limit:=${WHEEL_VELOCITY_LIMIT}"
if [[ -n "${SPAWN}" ]]; then
    IFS=, read -r spawn_x spawn_y spawn_yaw <<< "${SPAWN}"
    SIM_CMD+=" x:=${spawn_x} y:=${spawn_y} yaw:=$(awk -v d="${spawn_yaw}" 'BEGIN{printf "%.6f", d * atan2(0, -1) / 180}')"
fi
SIM_CMD+=" 'gazebo_args:=${GAZEBO_ARGS}'"
new_window sim --ct "${SIM_CMD}"
log "waiting for the rover's IMU in Gazebo (${IMU_TOPIC}) ..."
in_ct "deadline=\$((SECONDS + ${STAGE_TIMEOUT}));
    until timeout 10 gz topic -e -n 1 -t '${IMU_TOPIC}' 2>/dev/null | grep -q angular_velocity; do
        (( SECONDS < deadline )) || exit 1; sleep 1
    done" || fail "no IMU data from Gazebo within ${STAGE_TIMEOUT} s (log ${STATE_DIR}/sim.log)"
log "checking that Gazebo answers a service call (/gazebo/worlds) ..."
worlds=$(in_ct "gz service -s /gazebo/worlds --reqtype gz.msgs.Empty --reptype gz.msgs.StringMsg_V --timeout 5000 --req ''") \
    || fail "Gazebo does not answer /gazebo/worlds"
grep -q "\"${WORLD}\"" <<< "${worlds}" || fail "Gazebo world is not '${WORLD}': ${worlds}"
stage_done "2 Gazebo + rover IMU"

# ── 3. rover_monitor → Control Center (the page shows the rover now) ───
log "Stage 3: rover_monitor with telemetry to the local MQTT broker"
MON_CMD="ros2 launch rover_monitor monitor.launch.py use_sim_time:=true use_gazebo:=true"
MON_CMD+=" depth_camera:=d435i tracking_expect_stream:=false enable_telemetry:=true bench_mode:=false"
MON_CMD+=" publisher_config_file:=${PUBLISHER_CONFIG}"
MON_CMD+=" drive_mode:=${DRIVE_MODE}"
new_window monitor --ct "${MON_CMD}"
ros_wait "${STAGE_TIMEOUT}" \
    'topic:^/monitor/health$' "rover health (/monitor/health)" "no /monitor/health (log ${STATE_DIR}/monitor.log)"
if wait_cc any "fresh rover health"; then
    stage_done "3 rover_monitor + Control Center"
else
    stage_done "3 rover_monitor (CC not confirmed)"
fi

# ── 4. PX4 SITL ────────────────────────────────────────────────────────
log "Stage 4: PX4 SITL (reversible ESC, as the rover; 0 = stop, as PX4's speed modes assume)"
new_window px4 --script ./scripts/start_px4_sitl.sh --reversible-drive "${PX4_SITL_SPEED_ARGS[@]+"${PX4_SITL_SPEED_ARGS[@]}"}"
ros_wait "${STAGE_TIMEOUT}" \
    'topic:^/fmu/out/vehicle_status(_v[0-9]+)?$' "PX4 vehicle status on ROS" \
    "no PX4 vehicle status within ${STAGE_TIMEOUT} s (log ${STATE_DIR}/px4.log)"
grep -aq "gz_bridge.*world: ${WORLD}" "${STATE_DIR}/px4.log" \
    || log "WARNING: PX4's log does not show its Gazebo bridge on world ${WORLD} yet"
stage_done "4 PX4 SITL"

# ── 5. px4_bringup: the drive mode + VO bridge ─────────────────────────
log "Stage 5: px4_bringup (${MODE_NAME} + VO bridge)"
PX4B_CMD="ros2 launch px4_bringup px4_bringup.launch.py enable_mode_node:=true mode_type:=${DRIVE_MODE}"
PX4B_CMD+=" enable_vo_bridge:=true odom_topic:=/t265/odom_base enable_vehicle_odometry:=true"
PX4B_CMD+=" reversible_drive:=true auto_activate:=true use_sim_time:=true"
# RoverManual's own full-throttle speed; Rover Speed Rate takes PX4's RO_MAX_THR_SPEED.
if [[ "${SPEED_PROFILE}" == "sim" && "${DRIVE_MODE}" == "manual" ]]; then
    PX4B_CMD+=" drive_calibration:=${DRIVE_CALIBRATION_FILE}"
fi
[[ -z "${RACE_SPEED_RATE_FILE}" ]] || PX4B_CMD+=" speed_rate_params:=${RACE_SPEED_RATE_FILE}"
new_window px4_bringup --ct "${PX4B_CMD}"
# The announcement is latched (transient local): session_wait.py takes the
# QoS from its publisher.
ros_wait "${STAGE_TIMEOUT}" \
    'topic:^/px4_modes/announce$' "the drive mode's announcement (/px4_modes/announce)" \
    "${MODE_NAME} did not announce itself (log ${STATE_DIR}/px4_bringup.log)" \
    'topic:^/fmu/in/vehicle_visual_odometry$' "odometry to PX4 (/fmu/in/vehicle_visual_odometry)" \
    "no odometry reaches PX4 (log ${STATE_DIR}/px4_bringup.log)"
wait_cc px4 "PX4 connected" || true
stage_done "5 px4_bringup"

# ── 6. Nav2 and RTAB-Map ───────────────────────────────────────────────
log "Stage 6: Nav2 active, RTAB-Map publishing"
stage_deadline=$((SECONDS + STAGE_TIMEOUT))
# RTAB-Map's info topic is /info in this launch (not /rtabmap/info).
ros_wait "${STAGE_TIMEOUT}" \
    'topic:^/(rtabmap/)?info$' "RTAB-Map (/info)" "RTAB-Map publishes nothing (log ${STATE_DIR}/sim.log)"
# The lifecycle manager's own word (scripts/lib/nav2_manager.sh). bt_navigator alone is not
# enough: on 2026-12-29 it was active and this stage passed at 11:50:19, the manager gave up at
# it at 11:50:21, and the route server after it never came up.
log "waiting for Nav2's lifecycle manager to report its nodes active ..."
until [[ "$(nav2_manager_word "${STATE_DIR}/sim.log")" == "active" ]]; do
    [[ "$(nav2_manager_word "${STATE_DIR}/sim.log")" != "aborted" ]] \
        || fail "Nav2's lifecycle manager aborted the bringup: $(nav2_manager_errors "${STATE_DIR}/sim.log") (log ${STATE_DIR}/sim.log)"
    if (( SECONDS >= stage_deadline )); then
        manager_last="$(nav2_manager_lines "${STATE_DIR}/sim.log" | tail -1)"
        fail "Nav2's lifecycle manager did not report its nodes active within ${STAGE_TIMEOUT} s. ${manager_last:+Its last line: }${manager_last:-No line of the manager in sim.log} (log ${STATE_DIR}/sim.log)"
    fi
    sleep 1
done
# What is left of the stage's time, and 10 s at least: the helper has to join the graph first.
stage_left=$((stage_deadline - SECONDS))
ros_wait "$((stage_left > 10 ? stage_left : 10))" \
    'lifecycle:/bt_navigator=active' "Nav2's bt_navigator to be active" \
    "Nav2 did not become active (log ${STATE_DIR}/sim.log)"
stage_done "6 Nav2 active"

# ── 7. The nodes a drive needs, in the ROS graph ──────────────────────
log "Stage 7: the nodes a drive needs in the ROS graph"
# Taken from healthy sessions. Which course nodes run depends on the course:
# the course localizer with any course, the route server and its relay with
# roads (lanes), the lane marking localizer with painted lines and lane
# markings on. Lane controller and markers on/off do not change the set.
DRIVE_NODES="/robot_state_publisher,/ros_gz_bridge,/sim_t265_odom_relay,/rgbd_sync,/rtabmap,/rgbd_to_scan"
DRIVE_NODES+=",/controller_server,/planner_server,/behavior_server,/bt_navigator,/velocity_smoother"
DRIVE_NODES+=",/collision_monitor,/lifecycle_manager_navigation,/local_costmap/local_costmap"
DRIVE_NODES+=",/global_costmap/global_costmap,${MODE_NODE},/px4_vision_odom,/px4_vehicle_odometry"
DRIVE_NODES+=",/telemetry_publisher"
if [[ -n "${COURSE_ARGS}" ]]; then
    DRIVE_NODES+=",/course_localizer"
    (( COURSE_ROADS == 0 )) || DRIVE_NODES+=",/route_server,/route_plan_relay"
    [[ "${LANE_MARKINGS}" != "true" ]] || (( COURSE_LINES == 0 )) || DRIVE_NODES+=",/lane_marking_localizer"
fi
# Everything was up by stage 6, so a node still missing after a minute will
# not come: Fast DDS in this image has a discovery fault that leaves a node
# running at 0 % CPU but gone from the graph, and only a restart clears it.
NODES_TIMEOUT=$(( STAGE_TIMEOUT < 60 ? STAGE_TIMEOUT : 60 ))
if ! ros_wait "${NODES_TIMEOUT}" "nodes:${DRIVE_NODES}" "the nodes a drive needs in the ROS graph" ""; then
    if [[ -z "${ROS_WAIT_MISSING}" ]]; then
        fail "the ROS graph could not be read (see ${STATE_DIR}/checks.log)"
    fi
    # shellcheck disable=SC2086  # one argument per node name
    while read -r node pid; do
        if [[ "${pid}" == "-" ]]; then
            log "${node}: not in the ROS graph and its process is not running (logs in ${STATE_DIR})"
        else
            log "${node} (pid ${pid}): alive but not in the ROS graph: restart the session"
        fi
    done < <(node_pids ${ROS_WAIT_MISSING})
    fail "not every node a drive needs is in the ROS graph (missing: ${ROS_WAIT_MISSING})"
fi
# TEST ONLY, from the environment (not an option): SIM_SESSION_TEST_STEP holds one
# more session_wait.py step for stage 7, e.g. 'topic:^/no_such_topic$', to show
# how a wait that does not pass is reported.
if [[ -n "${SIM_SESSION_TEST_STEP:-}" ]]; then
    log "TEST SETTING: SIM_SESSION_TEST_STEP ${SIM_SESSION_TEST_STEP}"
    ros_wait 20 "${SIM_SESSION_TEST_STEP}" "the test step ${SIM_SESSION_TEST_STEP}" \
        "the test step ${SIM_SESSION_TEST_STEP} did not pass (SIM_SESSION_TEST_STEP)"
fi
stage_done "7 drive nodes in the ROS graph"

if [[ "${COURSE}" != "none" && -n "${COURSE}" ]]; then
    # Unless the start is from the markers the localizer's status says what
    # is true (course -> map is published from the start, before the lane
    # lines back it); with markers only, course -> map means two markers were
    # seen.
    COURSE_POS=""
    MARKER_START="true"
    if [[ "${COURSE_MARKERS}" == "off" || ( -n "${COURSE_START}" && "${COURSE_START}" != "markers" ) ]]; then
        MARKER_START="false"
        if ros_wait 15 'text:/course_localizer/status:position=[a-z]*;source=[a-z_]*' "" ""; then
            COURSE_POS="${ROS_WAIT_MATCH[0]:-}"
        fi
    fi
    if [[ -n "${COURSE_POS}" ]]; then
        pos="${COURSE_POS%%;*}"; pos="${pos#position=}"
        src="${COURSE_POS##*source=}"
        case "${pos}" in
            confirmed)   if [[ "${src}" == "markers" ]]; then
                             log "course position confirmed by a marker fit"
                         else
                             log "course position confirmed by the lane lines (start: ${src:-none})"
                         fi ;;
            unconfirmed) log "course position from the start (${src:-none}), not yet confirmed by the lane lines" ;;
            *)           log "WARNING: course position unknown (start: ${src:-none}): see /course_localizer/status" ;;
        esac
    elif [[ "${MARKER_START}" == "false" ]]; then
        log "WARNING: no course position status from /course_localizer/status"
    elif ros_wait 15 'tf:course>map' "" ""; then
        log "course -> map is known (two markers seen)"
    else
        log "course -> map not known yet: it comes once two markers are seen"
    fi
fi
# The rover's own arming verdict as the page shows it (PX4 needs some
# seconds after the VO bridge starts before its position checks pass). The
# verdict follows the drive mode rover_monitor was started for (drive_mode).
curl -sf -m 3 "${CC_URL}/api/status${CC_ROVER_QS}" | python3 -c '
import json, sys
h = (json.load(sys.stdin).get("health") or {}).get("data") or {}
r = h.get("readiness") or {}
print("[readiness] %s, ready to arm: %s, drive mode %s (%s)" % (r.get("state"), bool(r.get("readyToArm")),
      r.get("driveMode"), r.get("driveModeState")))
for i in r.get("items", []):
    print("    %s %s: %s" % (i.get("severity"), i.get("part"), i.get("message")))
if r.get("driveMode") != sys.argv[1]:
    print("    WARNING: the verdict names drive mode %r, the session runs %r" % (r.get("driveMode"), sys.argv[1]))
' "${MODE_NAME}" 2>/dev/null || log "Control Center not reachable for the readiness verdict"

# The options the session runs with, for run_scenario.sh (host) and the
# scenario runner (container). LAUNCH_PID tells a running session from an
# ended one; LANE_MAP is the lane map this launch generated.
LAUNCH_PID="$(launch_pid)" || LAUNCH_PID=""
[[ -n "${LAUNCH_PID}" ]] \
    || log "WARNING: the simulation's launch process was not found; session.env names no LAUNCH_PID"
LANE_MAP=""
if [[ -n "${LAUNCH_PID}" ]] && (( COURSE_ROADS > 0 )); then
    LANE_MAP="$(in_ct "ls -d /tmp/course_map-\$(id -u)/${LAUNCH_PID}-*/lane_map.json 2>/dev/null | head -1")" \
        || LANE_MAP=""
fi
# Where the course position starts, as the launch resolves it (robot_bringup course_start): the
# markers when on, else the place the rover starts at; empty = no start position.
EFFECTIVE_COURSE_START=""
if [[ -n "${COURSE_ARGS}" ]]; then
    spawn_place="${START_PLACE:-${COURSE_SIM_START}}"
    if [[ -n "${COURSE_START}" ]]; then
        EFFECTIVE_COURSE_START="${COURSE_START}"
    elif [[ "${COURSE_MARKERS}" == "on" ]]; then
        EFFECTIVE_COURSE_START="markers"
    elif [[ -n "${spawn_place}" && "${spawn_place}" != "none" ]]; then
        EFFECTIVE_COURSE_START="place:${spawn_place}"
    fi
fi
SESSION_ENV_TEXT="$(
    echo "# Options of the simulator session ${NAME}, written by start_sim_session.sh once"
    echo "# the session was ready. Values are shell-quoted. Read by run_scenario.sh and the"
    echo "# scenario runner; stop_sim_session.sh removes the host's copy."
    for kv in \
        "SESSION_NAME=${NAME}" \
        "SESSION_STARTED=$(date -d "@${T0}" -Iseconds)" \
        "SESSION_READY=$(date -Iseconds)" \
        "LAUNCH_PID=${LAUNCH_PID}" \
        "STARTED_BY=${STARTED_BY}" \
        "DOMAIN=${DOMAIN}" \
        "GZ_PARTITION=${NAME}" \
        "GZ_IP=127.0.0.1" \
        "WORLD=${WORLD}" \
        "COURSE=${COURSE}" \
        "COURSE_NAME=${COURSE_NAME}" \
        "COURSE_FILE=${COURSE_FILE}" \
        "START_PLACE=${START_PLACE:-${COURSE_SIM_START}}" \
        "LANE_MAP=${LANE_MAP}" \
        "LANE_CONTROLLER=${LANE_CONTROLLER}" \
        "SPEED_PROFILE=${SPEED_PROFILE}" \
        "RACE_WHEELS=${RACE_WHEELS}" \
        "RACE_LINE=${RACE_LINE}" \
        "MAX_SPEED_MPS=${MAX_SPEED_MPS}" \
        "SPAWN=${SPAWN}" \
        "LANE_BORROW=${LANE_BORROW}" \
        "ONCOMING_TRAFFIC=${ONCOMING_TRAFFIC}" \
        "BAY_PARKING=${BAY_PARKING}" \
        "DRIVE_MODE=${DRIVE_MODE}" \
        "CONTROLLER_LOG_LEVEL=${CONTROLLER_LOG_LEVEL}" \
        "LANE_MARKINGS=${LANE_MARKINGS}" \
        "COURSE_MARKERS=${COURSE_MARKERS}" \
        "COURSE_START=${EFFECTIVE_COURSE_START}" \
        "COURSE_POSE_FILE=${COURSE_POSE_FILE}" \
        "MARKER_SURVEY_ERROR=${SURVEY_ERROR}" \
        "MARKERS_FIRST_ONLY=${MARKERS_FIRST_ONLY}" \
        "SIM_ODOM_DRIFT=${ODOM_DRIFT}" \
        "START_POSE_ERROR=${START_POSE_ERROR}" \
        "LANE_FRAME_DUMP=${LANE_FRAME_DUMP}" \
        "MARKER_PLATES=${MARKER_PLATES}" \
        "RTABMAP_DB=${RTABMAP_DB}" \
        "RTABMAP_LOCALIZATION=${RTABMAP_LOCALIZATION}" \
        "GUI=${GUI}"; do
        printf '%s=%q\n' "${kv%%=*}" "${kv#*=}"
    done
    # Only when asked for: a session without the option has the keys it always had
    # (scripts/global_start/run.py session-check compares them).
    [[ "${MONITOR_SPEED_ONLY:-auto}" == "auto" ]] || printf 'MONITOR_SPEED_ONLY=%q\n' "${MONITOR_SPEED_ONLY}"
)"
printf '%s\n' "${SESSION_ENV_TEXT}" > "${STATE_DIR}/session.env"
in_ct "printf '%s\n' $(printf '%q' "${SESSION_ENV_TEXT}") > '${CT_DIR}/session.env'" \
    || fail "could not write ${CT_DIR}/session.env in the container"

echo ""
echo "Stage times:"
printf '  %s\n' "${STAGE_LINES[@]}"
echo "  total                              $(( $(date +%s) - T0 ))s"
echo ""
echo "Session ${NAME} is up. Control Center: ${CC_URL}"
echo "  Drive mode ${MODE_NAME} (${DRIVE_MODE}) selects itself while disarmed; arm, then drive or send a goal."
echo "  Panes: tmux attach -t ${NAME}    Logs: ${STATE_DIR}"
echo "  Options: ${STATE_DIR}/session.env (container: ${CT_DIR}/session.env)"
echo "  Driving scenarios: ./scripts/run_scenario.sh NAME --domain ${DOMAIN}"
echo "  ROS on the host side: ROS_DOMAIN_ID=${DOMAIN} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS="
echo "  Stop: ./scripts/stop_sim_session.sh --domain ${DOMAIN}"
