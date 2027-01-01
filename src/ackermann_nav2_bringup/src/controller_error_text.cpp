#include "ackermann_nav2_bringup/controller_error_text.hpp"

#include <algorithm>
#include <cctype>
#include <regex>
#include <string>
#include <utility>

namespace ackermann_nav2_bringup
{

namespace
{

// The controller server's own texts (Nav2 1.3.11 nav2_controller/src/controller_server.cpp); each
// is thrown in one place and belongs to one code.
const char kUnknownController[] = "Failed to find controller name: ";   // 101
const char kPatienceExceeded[] = "Controller patience exceeded";        // 104
const char kNoProgress[] = "Failed to make progress";                   // 105

/// The code a text belongs to when the controller server uses it for one code only, else 0.
uint16_t codeOfFixedText(const std::string & text)
{
  if (text.rfind(kUnknownController, 0) == 0) {
    return 101;
  }
  if (text == kPatienceExceeded) {
    return 104;
  }
  if (text == kNoProgress) {
    return 105;
  }
  return 0;
}

bool canBelongTo(uint16_t code, const std::string & text)
{
  const uint16_t only = codeOfFixedText(text);
  const bool code_has_fixed_text = code == 101 || code == 104 || code == 105;
  return !text.empty() && (only == code || (only == 0 && !code_has_fixed_text));
}

/// The action server's own lines ("[follow_path] [ActionServer] Aborting handle.") are no cause.
bool isActionServerLine(const std::string & text)
{
  return text.find("[ActionServer]") != std::string::npos;
}

}  // namespace

std::string cleanLogText(const std::string & text)
{
  static const std::regex ansi("\x1b\\[[0-9;?]*[A-Za-z]");
  static const std::regex prefix(
    "^(\\[[^\\]]+\\] )?\\[(DEBUG|INFO|WARN|ERROR|FATAL)\\] \\[[0-9.]+\\] \\[[^\\]]+\\]: ?");
  const std::string plain = std::regex_replace(text.substr(0, kMaxRawLength), ansi, "");
  std::string line;
  for (const char c : plain) {
    const auto u = static_cast<unsigned char>(c);
    if (std::isspace(u) || std::iscntrl(u)) {
      if (!line.empty() && line.back() != ' ') {
        line += ' ';
      }
    } else {
      line += c;
    }
  }
  line = std::regex_replace(line, prefix, "", std::regex_constants::format_first_only);
  while (!line.empty() && line.back() == ' ') {
    line.pop_back();
  }
  if (line.size() > kMaxTextLength) {
    std::size_t end = kMaxTextLength - 3;
    // Not inside a UTF-8 character: its following bytes are 10xxxxxx.
    while (end > 0 && (static_cast<unsigned char>(line[end]) & 0xC0) == 0x80) {
      --end;
    }
    line = line.substr(0, end) + "...";
  }
  return line;
}

void keepLogLine(std::deque<LogLine> & lines, LogLine line)
{
  if (line.severity == LogSeverity::kWarn) {
    if (isActionServerLine(line.text)) {
      return;
    }
    if (!lines.empty() && lines.back().severity == LogSeverity::kWarn) {
      lines.pop_back();
    }
  }
  lines.push_back(std::move(line));
  if (lines.size() > kMaxLogLines) {
    lines.pop_front();
  }
}

std::string controllerErrorText(
  const std::deque<LogLine> & lines, const std::string & controller_logger, uint16_t code,
  int64_t goal_start_ns, int64_t code_set_ns)
{
  if (!isControllerCode(code)) {
    return std::string();
  }
  const int64_t earliest = std::max(goal_start_ns, code_set_ns - kLineToCodeNs);
  // The last ERROR of the controller server up to the code: the server wrote it for this code.
  auto error = lines.rend();
  for (auto it = lines.rbegin(); it != lines.rend(); ++it) {
    if (it->severity == LogSeverity::kError && it->logger == controller_logger &&
      it->stamp_ns >= earliest && it->stamp_ns <= code_set_ns)
    {
      error = it;
      break;
    }
  }
  if (error == lines.rend()) {
    return std::string();
  }
  const std::string text = cleanLogText(error->text);
  if (!canBelongTo(code, text)) {
    return std::string();   // about something else: no text rather than a wrong one
  }
  if (code != 104) {
    return text;
  }
  for (auto it = std::next(error); it != lines.rend(); ++it) {
    if (it->severity != LogSeverity::kWarn || it->logger != controller_logger ||
      isActionServerLine(it->text))
    {
      continue;
    }
    if (it->stamp_ns < goal_start_ns || it->stamp_ns < error->stamp_ns - kWarnToErrorNs) {
      break;
    }
    const std::string cause = cleanLogText(it->text);
    return cause.empty() ? text : cleanLogText(text + "; last warning: " + cause);
  }
  return text;
}

}  // namespace ackermann_nav2_bringup
