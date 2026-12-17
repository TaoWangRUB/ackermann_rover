#include "rover_monitor/restart_request.hpp"

#include <cmath>
#include <cstddef>
#include <fstream>
#include <string_view>

#include "rover_monitor/network_files.hpp"

namespace rover_monitor
{
namespace restart
{

namespace
{

constexpr std::size_t kMaxIdBytes = 128;
constexpr std::size_t kMaxQuotedBytes = 32;

struct ScopeText
{
  const char * scope;
  const char * accepted;  // fits "The rover restarts <accepted>."
};

// The supervisor's table (supervisor_policy.RESTART_SCOPES), in its order.
constexpr ScopeText kScopes[] = {
  {"all", "its software: cameras, map, navigation, the link to the flight controller and "
    "the recorder"},
  {"tracking_camera", "both cameras, and with them the map and navigation"},
  {"depth_camera", "the depth camera"},
  {"slam", "the map and navigation"},
  {"navigation", "navigation"},
  {"px4_link", "the link to the flight controller and the drive mode"},
};

// A part id of the supervisor's state file, for "already restarting ...".
std::string part_words(std::string_view part)
{
  if (part == "stack") {return "its software";}
  if (part == "tracking_camera") {return "the tracking camera";}
  if (part == "depth_camera") {return "the depth camera";}
  if (part == "slam") {return "the map";}
  if (part == "navigation") {return "navigation";}
  if (part == "px4_link") {return "the link to the flight controller";}
  if (part == "drive_mode") {return "the drive program";}
  if (part == "monitor") {return "its health monitor";}
  return "one of its parts";
}

std::string hold_refusal(const std::string & hold)
{
  if (hold == "armed") {
    return kRefusedArmed;
  }
  if (hold == "was_armed") {
    return kRefusedArmedNoStatus;
  }
  if (hold == "target_inactive") {
    return "The rover's software is stopped as a whole: nothing is restarted from the page.";
  }
  if (hold == "units_unknown") {
    return "The rover cannot read the state of its parts right now: try again in a minute.";
  }
  return "The rover's supervisor takes no action right now (" + hold + "): try again later.";
}

}  // namespace

bool is_valid_scope(const std::string & scope)
{
  for (const ScopeText & entry : kScopes) {
    if (scope == entry.scope) {
      return true;
    }
  }
  return false;
}

std::string refusal(const std::string & scope, const Facts & facts)
{
  if (!is_valid_scope(scope)) {
    return "Unknown restart \"" + network::one_line(scope, kMaxQuotedBytes) +
           "\": the rover knows all, tracking_camera, depth_camera, slam, navigation and "
           "px4_link.";
  }
  // What PX4 last reported counts: armed and then silent is still armed.
  if (facts.armed) {
    return facts.px4_heard ? kRefusedArmed : kRefusedArmedNoStatus;
  }
  // Without a supervisor nobody takes the request, and "accepted" would
  // promise a restart that never comes.
  if (!facts.supervisor ||
    !(std::fabs(static_cast<double>(facts.now_epoch_s - facts.supervisor->updated)) <=
    kSupervisorStaleS))
  {
    return kRefusedNoSupervisor;
  }
  const readiness::SupervisorState & sup = *facts.supervisor;
  if (sup.mode == "off") {
    return kRefusedNoSupervisor;
  }
  if (sup.mode != "active") {
    return "The rover's supervisor only watches here (mode " +
           network::one_line(sup.mode, kMaxQuotedBytes) +
           "): nothing is restarted from the page.";
  }
  if (facts.pause_file || sup.state == "paused") {
    return kRefusedPaused;
  }
  if (!sup.hold.empty()) {
    return hold_refusal(sup.hold);
  }
  if (!sup.acting_on.empty()) {
    return "The rover is already restarting " + part_words(sup.acting_on) +
           ": try again once that is done.";
  }
  return {};
}

std::string accepted_message(const std::string & scope)
{
  for (const ScopeText & entry : kScopes) {
    if (scope == entry.scope) {
      return std::string("The rover restarts ") + entry.accepted +
             ". The page shows it while it runs.";
    }
  }
  return "The rover restarts one of its parts.";
}

std::string format_request(
  const std::string & cmd_id, const std::string & scope, int64_t requested_epoch_s)
{
  return "id=" + network::one_line(cmd_id, kMaxIdBytes) +
         "\nscope=" + network::one_line(scope, kMaxQuotedBytes) +
         "\nrequested=" + std::to_string(requested_epoch_s) + "\n";
}

std::optional<readiness::SupervisorState> read_supervisor_state(const std::string & path)
{
  if (path.empty()) {
    return std::nullopt;
  }
  std::ifstream file(path, std::ios::in | std::ios::binary);
  if (!file) {
    return std::nullopt;
  }
  // The file is a handful of short lines; never read more than this.
  char buffer[4096];
  file.read(buffer, sizeof(buffer));
  const std::streamsize size = file.gcount();
  if (size <= 0) {
    return std::nullopt;
  }
  return readiness::parse_supervisor_state(std::string(buffer, static_cast<std::size_t>(size)));
}

}  // namespace restart
}  // namespace rover_monitor
