// Which line of the controller server's log becomes the reason of a failed goal
// (controller_error_text.hpp), without ROS. The lines are console lines of recorded simulator
// sessions, copied as they are, for the codes the recordings have (104, 105, 107). No recording
// has a 100, 101, 102, 103 or 106: those texts are copied from the code that throws them (Nav2
// 1.3.11 nav2_controller/src/controller_server.cpp, the 1.3.11 Regulated Pure Pursuit and
// frenet_pursuit_controller.cpp), behind a made-up stamp.
#include <gtest/gtest.h>

#include <cstdint>
#include <deque>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>

#include "ackermann_nav2_bringup/controller_error_text.hpp"

using ackermann_nav2_bringup::cleanLogText;
using ackermann_nav2_bringup::controllerErrorText;
using ackermann_nav2_bringup::keepLogLine;
using ackermann_nav2_bringup::kLineToCodeNs;
using ackermann_nav2_bringup::kMaxLogLines;
using ackermann_nav2_bringup::kMaxRawLength;
using ackermann_nav2_bringup::kMaxTextLength;
using ackermann_nav2_bringup::LogLine;
using ackermann_nav2_bringup::LogSeverity;

namespace
{

constexpr int64_t kMs = 1000000;
const char kServer[] = "controller_server";

// artifacts/ai/open-tasks-sim/s2/session_F/sim.log (stop_for_box_abort, goal ended with 105)
const char k105Warn[] =
  "[controller_server-17] [WARN] [1798452029.101105914] [controller_server]: FollowLane: obstacle "
  "on the trajectory, stopping before it";
const char k105[] =
  "[controller_server-17] [ERROR] [1798452035.400935100] [controller_server]: Failed to make "
  "progress";
const char k105Aborting[] =
  "[controller_server-17] [WARN] [1798452035.401143426] [controller_server]: [follow_path] "
  "[ActionServer] Aborting handle.";
// The same log at the start of the session: an ERROR that is no FollowPath's reason.
const char kInflation[] =
  "[controller_server-17] [ERROR] [1798451794.279731315] [controller_server]: Inflation layer "
  "either not found or inflation is not set sufficiently for optimized non-circular collision "
  "checking capabilities.";
// artifacts/ai/open-tasks-sim/s6/A2-1.logs/sim.log (park_beside_parked, 104)
const char k104WarnEarlier[] =
  "[controller_server-17] [WARN] [1798460095.150911433] [controller_server]: "
  "RegulatedPurePursuitController detected collision ahead!";
const char k104Warn[] =
  "[controller_server-17] [WARN] [1798460095.250937428] [controller_server]: "
  "RegulatedPurePursuitController detected collision ahead!";
const char k104[] =
  "[controller_server-17] [ERROR] [1798460095.251029247] [controller_server]: Controller patience "
  "exceeded";
// artifacts/ai/d435i-stall/sim_20261219/pass_box_at_lane_edge/sim_session_78_sim.log (107)
const char k107[] =
  "[controller_server-17] [ERROR] [1797699310.424538486] [controller_server]: FollowLane: the lane "
  "has been blocked for 123 s: the rover has waited 120 s (borrow_wait_limit_s 120 s) before the "
  "obstacle, 0.85 m between its footprint and it, with no pass through the oncoming lane possible "
  "and its own lane not free; the goal ends here, the rover stands at 8.88 m along the path";
const char k107Text[] =
  "FollowLane: the lane has been blocked for 123 s: the rover has waited 120 s "
  "(borrow_wait_limit_s 120 s) before the obstacle, 0.85 m between its footprint and it, with no "
  "pass through the oncoming lane possible and its own lane not free; the goal ends here, the "
  "rover stands at 8.88 m along the path";

/// A console line as the /rosout message of the same log call.
LogLine line(const std::string & console)
{
  static const std::regex format(
    "\\[[^\\]]+\\] \\[(WARN|ERROR)\\] \\[(\\d+)\\.(\\d{9})\\] \\[([^\\]]+)\\]: (.*)");
  std::smatch m;
  if (!std::regex_match(console, m, format)) {
    throw std::runtime_error("no log line: " + console);
  }
  return LogLine{std::stoll(m[2]) * 1000000000 + std::stoll(m[3]),
    m[1] == "ERROR" ? LogSeverity::kError : LogSeverity::kWarn, m[4], m[5]};
}

std::deque<LogLine> lines(const std::vector<std::string> & console)
{
  std::deque<LogLine> out;
  for (const auto & c : console) {
    out.push_back(line(c));
  }
  return out;
}

/// The text for code when the tree got the code 20 ms after the last line and the goal had
/// started a minute before.
std::string textFor(uint16_t code, const std::deque<LogLine> & log)
{
  const int64_t code_set = log.back().stamp_ns + 20 * kMs;
  return controllerErrorText(log, kServer, code, code_set - 60000 * kMs, code_set);
}

}  // namespace

TEST(ControllerErrorText, RecordedLinesGiveTheirText)
{
  EXPECT_EQ(textFor(105, lines({k105Warn, k105, k105Aborting})), "Failed to make progress");
  EXPECT_EQ(textFor(107, lines({k107})), k107Text);
  EXPECT_EQ(
    textFor(104, lines({k104WarnEarlier, k104Warn, k104})),
    "Controller patience exceeded; last warning: RegulatedPurePursuitController detected "
    "collision ahead!");
}

TEST(ControllerErrorText, TheOtherCodesTakeWhatTheControllerServerThrows)
{
  const std::vector<std::pair<uint16_t, std::string>> cases{
    {100, "Failed to find goal checker name: park_goal_checker"},
    {101, "Failed to find controller name: ParkPath"},
    {102, "Failed to obtain robot pose"},
    {103, "Path is empty."},
    {103, "FrenetPursuitController: no path"},
    {106, "RegulatedPurePursuitController detected collision ahead!"},
    {107, "Costmap timed out waiting for update"}};
  for (const auto & [code, text] : cases) {
    const std::deque<LogLine> log{{1000 * kMs, LogSeverity::kError, kServer, text}};
    EXPECT_EQ(textFor(code, log), text) << code;
  }
}

TEST(ControllerErrorText, OnlyControllerCodes)
{
  const auto log = lines({k107});
  for (const uint16_t code : {0, 91, 95, 99, 108, 204, 404}) {
    EXPECT_EQ(textFor(code, log), "") << code;
  }
}

TEST(ControllerErrorText, OnlyTheControllerServersOwnLogger)
{
  for (const std::string name : {"planner_server", "local_costmap.local_costmap",
      "controller_server.x", "other.controller_server", ""})
  {
    auto log = lines({k107});
    log.back().logger = name;
    EXPECT_EQ(textFor(107, log), "") << name;
  }
  // In a namespace the server's logger has it too.
  auto log = lines({k107});
  log.back().logger = "arcanine.controller_server";
  const int64_t t = log.back().stamp_ns;
  EXPECT_EQ(controllerErrorText(log, "arcanine.controller_server", 107, t - kMs, t + kMs),
    k107Text);
}

TEST(ControllerErrorText, NothingFromBeforeTheGoal)
{
  const auto log = lines({k105});
  const int64_t t = log.back().stamp_ns;
  EXPECT_EQ(controllerErrorText(log, kServer, 105, t + 1, t + 20 * kMs), "");
  EXPECT_EQ(controllerErrorText(log, kServer, 105, t, t + 20 * kMs), "Failed to make progress");
  // Nor the WARN before a 104.
  const auto log104 = lines({k104Warn, k104});
  const int64_t t104 = log104.back().stamp_ns;
  EXPECT_EQ(
    controllerErrorText(log104, kServer, 104, t104, t104 + 20 * kMs),
    "Controller patience exceeded");
}

TEST(ControllerErrorText, OnlyTheLineOfTheTryThatGaveTheCode)
{
  // An earlier try's line, while the line of the try that gave the code has not arrived yet.
  const auto log = lines({k105});
  const int64_t t = log.back().stamp_ns;
  const int64_t start = t - 60000 * kMs;
  EXPECT_EQ(controllerErrorText(log, kServer, 105, start, t + kLineToCodeNs), "Failed to make progress");
  EXPECT_EQ(controllerErrorText(log, kServer, 105, start, t + kLineToCodeNs + 1), "");
  // The code is left from an earlier try and the server has written something else since: the
  // text of the code's own try.
  auto later = log;
  later.push_back(LogLine{t + 5000 * kMs, LogSeverity::kError, kServer, "Path is empty."});
  EXPECT_EQ(controllerErrorText(later, kServer, 105, start, t + 20 * kMs), "Failed to make progress");
}

TEST(ControllerErrorText, ALineOfAnotherCodeIsNotUsed)
{
  // The last ERROR before the code is about something else: no text, not an older line either.
  auto log = lines({k105});
  auto other = line(kInflation);
  other.stamp_ns = log.back().stamp_ns + 5 * kMs;
  log.push_back(other);
  EXPECT_EQ(textFor(105, log), "");
  EXPECT_EQ(textFor(104, log), "");
  EXPECT_EQ(textFor(101, log), "");
  // The texts that the server uses for one code only, against every other code.
  for (const uint16_t code : {100, 101, 102, 103, 106, 107}) {
    EXPECT_EQ(textFor(code, lines({k105})), "") << code;
    EXPECT_EQ(textFor(code, lines({k104Warn, k104})), "") << code;
  }
  EXPECT_EQ(textFor(105, lines({k104Warn, k104})), "");
  EXPECT_EQ(textFor(104, lines({k105})), "");
}

TEST(ControllerErrorText, TheWarnBefore104)
{
  // Without a WARN, with one of an earlier cycle only, or with the action server's: 104 alone.
  EXPECT_EQ(textFor(104, lines({k104})), "Controller patience exceeded");
  auto early = lines({k104Warn, k104});
  early.front().stamp_ns = early.back().stamp_ns - 101 * kMs;
  EXPECT_EQ(textFor(104, early), "Controller patience exceeded");
  auto action_server = lines({k105Aborting, k104});
  action_server.front().stamp_ns = action_server.back().stamp_ns - kMs;
  EXPECT_EQ(textFor(104, action_server), "Controller patience exceeded");
  // Another node's WARN between them is passed over.
  auto between = lines({k104Warn, k104Warn, k104});
  between[1].logger = "behavior_server";
  between[1].text = "something else";
  EXPECT_EQ(
    textFor(104, between),
    "Controller patience exceeded; last warning: RegulatedPurePursuitController detected "
    "collision ahead!");
  // The WARN belongs to 104 only.
  EXPECT_EQ(textFor(105, lines({k105Warn, k105})), "Failed to make progress");
}

TEST(ControllerErrorText, NoLines)
{
  EXPECT_EQ(controllerErrorText({}, kServer, 105, 0, 1000 * kMs), "");
  // Only a WARN: no reason.
  EXPECT_EQ(textFor(106, lines({k104Warn})), "");
}

TEST(KeepLogLine, WarningsDoNotPushOutAnError)
{
  // A 104 with its cause, then a hundred control cycles with a warning each.
  std::deque<LogLine> kept;
  const auto log = lines({k104WarnEarlier, k104Warn, k104});
  for (const auto & l : log) {
    keepLogLine(kept, l);
  }
  const int64_t t = log.back().stamp_ns;
  for (int i = 1; i <= 100; ++i) {
    keepLogLine(kept, LogLine{t + i * 100 * kMs, LogSeverity::kWarn, kServer, "a later cycle"});
  }
  EXPECT_LE(kept.size(), kMaxLogLines);
  EXPECT_EQ(
    controllerErrorText(kept, kServer, 104, t - 60000 * kMs, t + 20 * kMs),
    "Controller patience exceeded; last warning: RegulatedPurePursuitController detected "
    "collision ahead!");
  // A second 104 without a warning in its own cycle does not get the one of the cycle before.
  const int64_t second = t + 100 * 100 * kMs + 101 * kMs;
  keepLogLine(kept, LogLine{second, LogSeverity::kError, kServer, "Controller patience exceeded"});
  EXPECT_EQ(
    controllerErrorText(kept, kServer, 104, t - 60000 * kMs, second + 20 * kMs),
    "Controller patience exceeded");
}

TEST(KeepLogLine, TheActionServersWarningDoesNotReplaceTheCause)
{
  std::deque<LogLine> kept;
  auto action_server = line(k105Aborting);
  const auto log = lines({k104Warn, k104});
  action_server.stamp_ns = log.front().stamp_ns;
  keepLogLine(kept, log.front());
  keepLogLine(kept, action_server);
  keepLogLine(kept, log.back());
  EXPECT_EQ(
    textFor(104, kept),
    "Controller patience exceeded; last warning: RegulatedPurePursuitController detected "
    "collision ahead!");
}

TEST(KeepLogLine, ErrorsAreBoundedTooAndTheNewestStay)
{
  std::deque<LogLine> kept;
  for (int i = 0; i < 1000; ++i) {
    keepLogLine(kept, LogLine{i * 100 * kMs, LogSeverity::kWarn, kServer, "w"});
    keepLogLine(
      kept, LogLine{i * 100 * kMs + 1, LogSeverity::kError, kServer, "e" + std::to_string(i)});
    ASSERT_LE(kept.size(), kMaxLogLines);
  }
  EXPECT_EQ(textFor(107, kept), "e999");
}

TEST(CleanLogText, OneLineWithoutColoursAndPrefix)
{
  EXPECT_EQ(cleanLogText(k107), k107Text);
  EXPECT_EQ(cleanLogText(std::string("\x1b[31m") + k105 + "\x1b[0m\n"), "Failed to make progress");
  EXPECT_EQ(cleanLogText("  two\nlines\t and\r\n a tab "), "two lines and a tab");
  EXPECT_EQ(cleanLogText(""), "");
  EXPECT_EQ(cleanLogText(" \n"), "");
  // Brackets of the text itself stay.
  EXPECT_EQ(cleanLogText("[follow_path] [ActionServer] x"), "[follow_path] [ActionServer] x");
}

TEST(CleanLogText, AtMostTheLengthCap)
{
  EXPECT_LT(cleanLogText(k107).size(), kMaxTextLength);
  EXPECT_EQ(cleanLogText(std::string(kMaxTextLength, 'a')), std::string(kMaxTextLength, 'a'));
  const std::string cut = cleanLogText(std::string(kMaxTextLength + 1, 'a'));
  EXPECT_EQ(cut, std::string(kMaxTextLength - 3, 'a') + "...");
  // Not through the middle of a character (two bytes each here).
  std::string umlauts;
  for (int i = 0; i < 400; ++i) {
    umlauts += "\xC3\xA4";
  }
  const std::string half = cleanLogText(umlauts);
  EXPECT_LE(half.size(), kMaxTextLength);
  EXPECT_EQ((half.size() - 3) % 2, 0u);
  EXPECT_EQ(half.substr(half.size() - 5), "\xC3\xA4...");
}

TEST(CleanLogText, AVeryLongLineIsCutBeforeTheRegularExpressions)
{
  // Uncut, each of these recurses once a character in one of the two expressions and overflows
  // the stack.
  const std::string open = "[" + std::string(2000000, 'a');
  EXPECT_EQ(cleanLogText(open), open.substr(0, kMaxTextLength - 3) + "...");
  const std::string digits = "[" + std::string(2000000, '1');
  EXPECT_EQ(cleanLogText("\x1b" + digits), digits.substr(0, kMaxTextLength - 3) + "...");
  // Colours and white space up to that cut do not count for the length of the result.
  std::string coloured;
  while (coloured.size() + 6 <= kMaxRawLength) {
    coloured += "\x1b[31m ";
  }
  coloured.replace(coloured.size() - 1, 1, "x");
  EXPECT_EQ(cleanLogText(coloured), "x");
}
