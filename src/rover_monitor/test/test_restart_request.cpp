// Restart from the page (design D8): the checks before a request goes to the
// supervisor, the request file's text, and reading the supervisor's state
// file. No ROS graph, no broker: telemetry_publisher::handle_restart only
// calls these and writes the file with network::write_file_atomically.

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>

#include <gtest/gtest.h>

#include "rover_monitor/network_files.hpp"
#include "rover_monitor/restart_request.hpp"

namespace restart = rover_monitor::restart;
namespace net = rover_monitor::network;
using rover_monitor::readiness::SupervisorState;

#ifndef TEST_TMP_DIR
#define TEST_TMP_DIR "test_tmp_restart"
#endif

namespace
{

constexpr int64_t kNow = 1795000000;
const char * const kScopes[] = {"tracking_camera", "slam", "navigation"};
// Scopes of the first version of the Restart card: a page that still sends
// one is refused.
const char * const kRemovedScopes[] = {"all", "depth_camera", "px4_link"};

// The supervisor's file as supervisor_policy.render_state() writes it.
const char kWatching[] =
  "updated=1795000000\nmode=active\nstate=watching\nacting_on=\naction=\n"
  "gave_up=\nwaiting=\nhold=\n";

std::string test_dir(const std::string & name)
{
  const std::filesystem::path dir = std::filesystem::path(TEST_TMP_DIR) / name;
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  return dir.string();
}

SupervisorState parsed(const std::string & text)
{
  const auto state = rover_monitor::readiness::parse_supervisor_state(text);
  EXPECT_TRUE(state.has_value()) << text;
  return state.value_or(SupervisorState());
}

// A disarmed rover with a supervisor that watches.
restart::Facts quiet()
{
  restart::Facts facts;
  facts.armed = false;
  facts.px4_heard = true;
  facts.supervisor = parsed(kWatching);
  facts.now_epoch_s = kNow + 1;
  return facts;
}

std::map<std::string, std::string> keys_of(const std::string & text)
{
  std::map<std::string, std::string> keys;
  size_t start = 0;
  while (start < text.size()) {
    const size_t end = text.find('\n', start);
    const std::string line = text.substr(start, end - start);
    const size_t eq = line.find('=');
    EXPECT_NE(eq, std::string::npos) << line;
    EXPECT_EQ(keys.count(line.substr(0, eq)), 0u) << line;
    keys[line.substr(0, eq)] = line.substr(eq + 1);
    start = end == std::string::npos ? text.size() : end + 1;
  }
  return keys;
}

}  // namespace

TEST(RestartScope, OnlyTheSupervisorsTable)
{
  for (const char * scope : kScopes) {
    EXPECT_TRUE(restart::is_valid_scope(scope)) << scope;
    EXPECT_EQ(restart::refusal(scope, quiet()), "") << scope;
  }
  for (const char * scope : {"", "monitor", "container", "SLAM", " slam", "slam\n", "stack",
      "rover-d435i.service"})
  {
    EXPECT_FALSE(restart::is_valid_scope(scope)) << scope;
    EXPECT_NE(restart::refusal(scope, quiet()).find("Unknown restart"), std::string::npos)
      << scope;
  }
}

TEST(RestartScope, RemovedScopesAreUnknown)
{
  for (const char * scope : kRemovedScopes) {
    EXPECT_FALSE(restart::is_valid_scope(scope)) << scope;
    EXPECT_EQ(restart::refusal(scope, quiet()),
      std::string("Unknown restart \"") + scope +
      "\": the rover knows tracking_camera, slam and navigation.") << scope;
  }
}

TEST(RestartScope, CheckedBeforeAnythingElse)
{
  restart::Facts facts = quiet();
  facts.armed = true;
  facts.supervisor.reset();
  EXPECT_EQ(restart::refusal("monitor", facts).rfind("Unknown restart \"monitor\"", 0), 0u);
}

TEST(RestartRefusal, Armed)
{
  restart::Facts facts = quiet();
  facts.armed = true;
  EXPECT_EQ(restart::refusal("tracking_camera", facts), restart::kRefusedArmed);
  // Armed when last heard, silent now: still armed.
  facts.px4_heard = false;
  EXPECT_EQ(restart::refusal("slam", facts), restart::kRefusedArmedNoStatus);
  // Never armed and silent: a missing flight controller does not stop it.
  facts.armed = false;
  EXPECT_EQ(restart::refusal("navigation", facts), "");
}

TEST(RestartRefusal, NoSupervisor)
{
  restart::Facts facts = quiet();
  facts.supervisor.reset();
  EXPECT_EQ(restart::refusal("slam", facts), restart::kRefusedNoSupervisor);
  // Older than 15 s, or dated further than that in the future.
  facts = quiet();
  facts.now_epoch_s = kNow + 16;
  EXPECT_EQ(restart::refusal("slam", facts), restart::kRefusedNoSupervisor);
  facts.now_epoch_s = kNow + 15;
  EXPECT_EQ(restart::refusal("slam", facts), "");
  facts.now_epoch_s = kNow - 16;
  EXPECT_EQ(restart::refusal("slam", facts), restart::kRefusedNoSupervisor);
  // A supervisor that is off.
  facts = quiet();
  facts.supervisor->mode = "off";
  EXPECT_EQ(restart::refusal("slam", facts), restart::kRefusedNoSupervisor);
}

TEST(RestartRefusal, NotActive)
{
  restart::Facts facts = quiet();
  facts.supervisor = parsed(
    "updated=1795000000\nmode=dry-run\nstate=dry-run\nacting_on=\nhold=\n");
  const std::string why = restart::refusal("navigation", facts);
  EXPECT_NE(why.find("mode dry-run"), std::string::npos) << why;
}

TEST(RestartRefusal, Paused)
{
  restart::Facts facts = quiet();
  facts.pause_file = true;
  EXPECT_EQ(restart::refusal("slam", facts), restart::kRefusedPaused);
  facts = quiet();
  facts.supervisor = parsed("updated=1795000000\nmode=active\nstate=paused\nhold=\n");
  EXPECT_EQ(restart::refusal("slam", facts), restart::kRefusedPaused);
}

TEST(RestartRefusal, WhatHoldsTheSupervisor)
{
  const std::map<std::string, std::string> holds = {
    {"armed", restart::kRefusedArmed},
    {"was_armed", restart::kRefusedArmedNoStatus},
    {"target_inactive", "stopped as a whole"},
    {"units_unknown", "cannot read the state of its parts"},
  };
  for (const auto & [hold, words] : holds) {
    restart::Facts facts = quiet();
    facts.supervisor->hold = hold;
    EXPECT_NE(restart::refusal("tracking_camera", facts).find(words), std::string::npos) << hold;
  }
  // As the file carries it.
  restart::Facts facts = quiet();
  facts.supervisor = parsed(
    "updated=1795000000\nmode=active\nstate=watching\nacting_on=\nhold=target_inactive\n");
  EXPECT_EQ(facts.supervisor->hold, "target_inactive");
  EXPECT_NE(restart::refusal("tracking_camera", facts), "");
}

TEST(RestartRefusal, AlreadyRestarting)
{
  restart::Facts facts = quiet();
  facts.supervisor = parsed(
    "updated=1795000000\nmode=active\nstate=acting\nacting_on=tracking_camera\n"
    "action=restarting the tracking camera (asked from the page)\nhold=\n");
  EXPECT_EQ(restart::refusal("navigation", facts),
    "The rover is already restarting the tracking camera: try again once that is done.");
  // The supervisor's own action on a part the page cannot restart.
  facts.supervisor->acting_on = "depth_camera";
  EXPECT_EQ(restart::refusal("slam", facts),
    "The rover is already restarting the depth camera: try again once that is done.");
}

TEST(RestartAccepted, PlainWordsPerScope)
{
  for (const char * scope : kScopes) {
    const std::string text = restart::accepted_message(scope);
    EXPECT_EQ(text.rfind("The rover restarts ", 0), 0u) << scope;
    for (const char * word : {"systemctl", ".service", "rover-", "XRCE"}) {
      EXPECT_EQ(text.find(word), std::string::npos) << scope;
    }
  }
}

TEST(RestartRequestFile, AsTheSupervisorParsesIt)
{
  EXPECT_EQ(restart::format_request("c0ffee-1", "tracking_camera", kNow),
    "id=c0ffee-1\nscope=tracking_camera\nrequested=1795000000\n");
  // An id from the page cannot add a key.
  const auto keys = keys_of(restart::format_request("a\nscope=navigation\r\nrequested=1", "slam", kNow));
  EXPECT_EQ(keys.size(), 3u);
  EXPECT_EQ(keys.at("scope"), "slam");
  EXPECT_EQ(keys.at("requested"), "1795000000");
  EXPECT_LE(
    keys_of(restart::format_request(std::string(1000, 'x'), "navigation", kNow)).at("id").size(),
    128u);
}

TEST(RestartRequestFile, WrittenAtomically)
{
  const std::string dir = test_dir("write");
  const std::string path = dir + "/restart.request";
  ASSERT_EQ(net::write_file_atomically(path, restart::format_request("id-1", "navigation", kNow)), "");
  std::ifstream file(path);
  const std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  EXPECT_EQ(text, "id=id-1\nscope=navigation\nrequested=1795000000\n");
  EXPECT_EQ(std::filesystem::status(path).permissions() & std::filesystem::perms::all,
    std::filesystem::perms(0644));
}

TEST(SupervisorStateFile, ReadWithoutJudgingItsAge)
{
  const std::string dir = test_dir("state");
  const std::string path = dir + "/supervisor.state";
  EXPECT_FALSE(restart::read_supervisor_state("").has_value());
  EXPECT_FALSE(restart::read_supervisor_state(path).has_value());
  {
    std::ofstream(path) << kWatching;
  }
  const auto state = restart::read_supervisor_state(path);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(state->mode, "active");
  EXPECT_EQ(state->state, "watching");
  {
    std::ofstream(path) << "nonsense\n";
  }
  EXPECT_FALSE(restart::read_supervisor_state(path).has_value());
}
