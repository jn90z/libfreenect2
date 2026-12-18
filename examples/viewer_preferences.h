#pragma once
// Small, versioned, bounded configuration file for the portable viewer.
// Parse into a temporary object: any invalid field leaves defaults intact.
#include "capture_settings.h"
#include <charconv>
#include <istream>
#include <ostream>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>

namespace kinect_viewer
{
struct ViewerPreferences
{
  CaptureSettings capture;
  std::string backend = "cpu";
  std::string serial; // empty means First available
  bool reconnect = true;

  bool valid() const
  {
    if (!capture.valid() || serial.size() > 128 ||
        (backend != "cpu" && backend != "cl" && backend != "clkde" &&
         backend != "cuda" && backend != "cudakde")) return false;
    for (unsigned char c : serial)
      if (c < 32 || c > 126) return false;
    return true;
  }
};
inline constexpr size_t preference_file_limit = 4096;

inline bool writePreferences(std::ostream &out, const ViewerPreferences &p)
{
  if (!p.valid()) return false;
  out << "K2VIEWER_SETTINGS=1\n"
      << "backend=" << p.backend << "\n"
      << "serial=" << p.serial << "\n"
      << "reconnect=" << int(p.reconnect) << "\n"
      << "exposure=" << p.capture.exposure << "\n"
      << "depth=" << p.capture.depth << "\n"
      << "bilateral=" << int(p.capture.bilateral) << "\n"
      << "edge_aware=" << int(p.capture.edge_aware) << "\n";
  return bool(out);
}
inline bool parseIndex(std::string_view value, size_t &out)
{
  if (value.empty()) return false;
  size_t n = 0;
  const auto result = std::from_chars(value.data(), value.data()+value.size(), n);
  if (result.ec != std::errc{} || result.ptr != value.data()+value.size()) return false;
  out = n;
  return true;
}
inline bool parseFlag(std::string_view value, bool &out)
{
  if (value == "0") { out = false; return true; }
  if (value == "1") { out = true; return true; }
  return false;
}
inline bool readPreferences(std::istream &in, ViewerPreferences &out)
{
  std::array<char, preference_file_limit+1> bytes{};
  in.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  const auto size = in.gcount();
  if (in.bad() || size <= 0 || size > static_cast<std::streamsize>(preference_file_limit)) return false;
  std::istringstream text(std::string(bytes.data(), static_cast<size_t>(size)));
  std::string line;
  const auto readLine = [&] {
    if (!std::getline(text, line)) return false;
    if (!line.empty() && line.back() == '\r') line.pop_back();
    return true;
  };
  if (!readLine() || line != "K2VIEWER_SETTINGS=1") return false;
  ViewerPreferences candidate;
  unsigned seen = 0;
  while (readLine())
  {
    if (line.empty()) continue;
    const size_t split = line.find('=');
    if (split == std::string::npos) return false;
    const std::string_view key(line.data(), split);
    const std::string_view value(line.data()+split+1, line.size()-split-1);
    unsigned field = 0;
    if (key == "backend") { field = 1u; candidate.backend = value; }
    else if (key == "serial") { field = 2u; candidate.serial = value; }
    else if (key == "reconnect") { field = 4u; if (!parseFlag(value, candidate.reconnect)) return false; }
    else if (key == "exposure") { field = 8u; if (!parseIndex(value, candidate.capture.exposure)) return false; }
    else if (key == "depth") { field = 16u; if (!parseIndex(value, candidate.capture.depth)) return false; }
    else if (key == "bilateral") { field = 32u; if (!parseFlag(value, candidate.capture.bilateral)) return false; }
    else if (key == "edge_aware") { field = 64u; if (!parseFlag(value, candidate.capture.edge_aware)) return false; }
    else return false;
    if (seen & field) return false;
    seen |= field;
  }
  if (seen != 127u || !candidate.valid()) return false;
  out = std::move(candidate);
  return true;
}
}
