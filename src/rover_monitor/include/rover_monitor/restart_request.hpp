#pragma once

// A restart of the rover's software asked for on the Control Center page
// (rover/cmd/restart). rover_monitor does not restart anything itself and
// calls no systemctl: it checks the request and hands it to the supervisor
// (scripts/rover_units/supervisor.py, root) through
//
//   restart.request  "id=<cmd_id>\nscope=<scope>\nrequested=<epoch s>\n",
//                    taken (renamed and removed) by the supervisor within a
//                    second; it checks everything again and may still refuse
//
// in /dev/shm/rover_units, next to the supervisor's state file. The checks are
// here without ROS dependencies and covered by test/test_restart_request.cpp;
// telemetry_publisher only calls them.
//
// Contract: openspec/changes/add-appliance-mode/design.md, section D8.

#include <cstdint>
#include <optional>
#include <string>

#include "rover_monitor/readiness.hpp"

namespace rover_monitor
{
namespace restart
{

// The supervisor's state file is rewritten every 2 s; older than this, no
// supervisor runs (the simulator and the tmux mode have none).
inline constexpr double kSupervisorStaleS = 15.0;

// Answers to the operator, for the Control Center's command acknowledgement.
inline constexpr char kRefusedArmed[] =
  "Disarm before restarting: the rover restarts nothing while it is armed.";
inline constexpr char kRefusedArmedNoStatus[] =
  "The rover was armed when the flight controller last answered, and it does not answer "
  "now: nothing is restarted until the flight controller reports disarmed.";
inline constexpr char kRefusedNoSupervisor[] =
  "No supervisor is running here, so nothing can be restarted from the page.";
inline constexpr char kRefusedPaused[] =
  "The rover's supervisor is paused (someone is working on the rover by hand): "
  "nothing is restarted from the page.";

// "all", "tracking_camera", "depth_camera", "slam", "navigation", "px4_link",
// exactly: the supervisor's table (supervisor_policy.RESTART_SCOPES).
bool is_valid_scope(const std::string & scope);

// What the rover knows when the command arrives.
struct Facts
{
  bool armed{false};         // the last state PX4 reported
  bool px4_heard{false};     // PX4's vehicle status arrives
  // The supervisor's state file as parsed, before any age check; unset when
  // it is missing or not understood.
  std::optional<readiness::SupervisorState> supervisor;
  int64_t now_epoch_s{0};
  bool pause_file{false};    // supervisor.pause exists
};

// The refusal in plain words, or an empty string when the request may be
// handed to the supervisor. Checked in this order: scope, armed, supervisor
// running (fresh state file), its mode, its pause, what holds it, an action
// it already runs.
std::string refusal(const std::string & scope, const Facts & facts);

// What the page tells the operator once the request is handed over.
std::string accepted_message(const std::string & scope);

// The request file's text. The id comes from the page, so it is made one
// line of valid UTF-8 first: it cannot add a key.
std::string format_request(
  const std::string & cmd_id, const std::string & scope, int64_t requested_epoch_s);

// The supervisor's state file, parsed but not judged by its age. Unset when
// the path is empty, the file is missing, unreadable or not understood.
std::optional<readiness::SupervisorState> read_supervisor_state(const std::string & path);

}  // namespace restart
}  // namespace rover_monitor
