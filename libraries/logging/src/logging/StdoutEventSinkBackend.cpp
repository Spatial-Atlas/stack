#include "logging/StdoutEventSinkBackend.hpp"

#include <chrono>
#include <iostream>
#include <string>
#include <string_view>

namespace spatial_atlas::logging {

std::string_view convertEventSeverityToString(const EventSeverity severity) {
  switch (severity) {
    case EventSeverity::kDebug:
      return "DEBUG";
    case EventSeverity::kInfo:
      return "INFO";
    case EventSeverity::kWarning:
      return "WARN";
    case EventSeverity::kError:
      return "ERROR";
    case EventSeverity::kFatal:
      return "FATAL";
  }
  return "INFO";
}

std::string_view convertEventSeverityToAnsiColor(const EventSeverity severity) {
  switch (severity) {
    case EventSeverity::kDebug:
      return "\x1b[32m";  // green
    case EventSeverity::kInfo:
      return "\x1b[37m";  // light gray
    case EventSeverity::kWarning:
      return "\x1b[33m";  // yellow
    case EventSeverity::kError:
      return "\x1b[31m";  // red
    case EventSeverity::kFatal:
      return "\x1b[35m";  // magenta
  }
  return "";
}

constexpr std::string_view kAnsiReset = "\x1b[0m";

void StdoutEventSinkBackend::publish(const std::string& identifier, const std::vector<LatencyMeasurement>& events) {
  if (identifier.empty()) {
    std::cerr << "[ERROR] Latency aggregate skipped: empty identifier." << std::endl;
    return;
  }
  std::cout << "[LATENCY] " << identifier << " count=" << events.size();
  for (const auto& event : events) {
    const double valueMs = std::chrono::duration<double, std::milli>(event.value_).count();
    std::cout << " " << event.identifier_ << "=" << valueMs << "ms";
  }
  std::cout << std::endl;
}

void StdoutEventSinkBackend::log(const ConsoleLogEvent& event) {
  std::ostream& stream =
      (event.severity_ == EventSeverity::kWarning || event.severity_ == EventSeverity::kError || event.severity_ == EventSeverity::kFatal)
          ? std::cerr
          : std::cout;
  stream << convertEventSeverityToAnsiColor(event.severity_) << "[" << convertEventSeverityToString(event.severity_) << "] "
         << event.message_ << kAnsiReset << std::endl;
}

}  // namespace spatial_atlas::logging
