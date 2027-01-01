// Which line of the controller server's log is the reason of a failed goal (no ROS types).
//
// Nav2 1.3.x gives a failed FollowPath a code (100 to 107) and no text: the controller server
// writes the exception's text (e.what()) into its log only and leaves the action result's
// error_msg empty. Nav2 1.4 and later put the same text into the result themselves. This is the
// choice of the line for the bridge in navigate_to_pose_with_error_msg.hpp; delete both at the
// move to such a Nav2.
//
// An empty text beats a wrong one. A line is taken only when
//  - it is an ERROR of the controller server's own logger (not of another node, not of its
//    costmap, whose logger has another name);
//  - it was written after the goal started and at most kLineToCodeNs before the behaviour tree
//    got the code. The controller server writes it just before it ends FollowPath, so this is
//    the line of the FollowPath that gave this code, also when the code is left from an earlier
//    try of the goal (Nav2 reports the lowest code of its error_code_names, so a 105 of an
//    earlier try hides a later route code 4xx; the text then is that 105's, as code and text
//    belong together) and when the server has written something else since;
//  - it can belong to the code: 101, 104 and 105 have one text each in the controller server.
#ifndef ACKERMANN_NAV2_BRINGUP__CONTROLLER_ERROR_TEXT_HPP_
#define ACKERMANN_NAV2_BRINGUP__CONTROLLER_ERROR_TEXT_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>

namespace ackermann_nav2_bringup
{

/// FollowPath's error codes (nav2_msgs/action/FollowPath: UNKNOWN to CONTROLLER_TIMED_OUT).
constexpr uint16_t kFirstControllerCode = 100;
constexpr uint16_t kLastControllerCode = 107;

/// From the ERROR line to the behaviour tree getting the code. The recorded goals had 21 to 30 ms
/// from the line to "Goal failed", which comes after the code. One second leaves room for a loaded
/// computer; between two tries of the lane trees lies a recovery (Wait 5 s or BackUp 0.30 m at
/// 0.15 m/s), so an earlier try's line is older.
constexpr int64_t kLineToCodeNs = 1000000000;

/// Code 104: the WARN with the cause is written in the same control cycle as the ERROR, at most
/// 0.15 ms before it in the recorded sessions; one period of the 10 Hz controller at most.
constexpr int64_t kWarnToErrorNs = 100000000;

/// The longest reason recorded (FollowLane's wait limit, code 107) has 299 characters.
constexpr std::size_t kMaxTextLength = 500;

/// What cleanLogText() reads of a line. libstdc++'s regular expressions recurse with every
/// character: a line of 50000 overflowed the stack, one of 20000 did not (measured). Four times the
/// longest result leaves room for colours and a prefix; only a line that is mostly colours and
/// white space can lose text here.
constexpr std::size_t kMaxRawLength = 4 * kMaxTextLength;

/// The lines keepLogLine() keeps: at least the last 25 ERROR lines of a goal. The code in the
/// result is that of the last FollowPath that ended, so its ERROR is among the newest.
constexpr std::size_t kMaxLogLines = 50;

enum class LogSeverity { kWarn, kError };

struct LogLine
{
  int64_t stamp_ns{0};   ///< system time, as the logger stamps it (also on simulated time)
  LogSeverity severity{LogSeverity::kError};
  std::string logger;
  std::string text;
};

inline bool isControllerCode(uint16_t code)
{
  return code >= kFirstControllerCode && code <= kLastControllerCode;
}

/// One line of plain text: no ANSI colours, no "[ERROR] [stamp] [name]: " in front, white space and
/// control characters as single spaces, at most kMaxTextLength bytes (then ending in "...").
std::string cleanLogText(const std::string & text);

/// Adds a line of the controller server (one logger, in the order written) to lines. Of WARNs in a
/// row only the last stays, the only one controllerErrorText() can use, so that warnings cannot
/// push out an ERROR; the action server's own WARNs are left out. At most kMaxLogLines lines.
void keepLogLine(std::deque<LogLine> & lines, LogLine line);

/// The reason for code among lines (oldest first); empty when none belongs to it. controller_logger:
/// the controller server's logger name. goal_start_ns, code_set_ns: system time at which the goal
/// started and the behaviour tree got the code. Code 104's own text says only that the patience is
/// over, so the WARN before it is added: "Controller patience exceeded; last warning: ...".
std::string controllerErrorText(
  const std::deque<LogLine> & lines, const std::string & controller_logger, uint16_t code,
  int64_t goal_start_ns, int64_t code_set_ns);

}  // namespace ackermann_nav2_bringup

#endif  // ACKERMANN_NAV2_BRINGUP__CONTROLLER_ERROR_TEXT_HPP_
