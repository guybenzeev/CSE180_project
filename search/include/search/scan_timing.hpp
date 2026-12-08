#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <map>
#include <optional>
#include <vector>

namespace warehouse_search
{

inline constexpr double kTurn = 6.283185307179586;
struct CompletedFrame
{
  std::optional<double> yaw;
  bool has_boxes{};
};
using CompletedFrames = std::map<std::int64_t, CompletedFrame>;
enum class ObservationDecision {waiting, complete, timeout};

inline std::size_t fresh_frames(
  const CompletedFrames & frames, std::int64_t first, std::int64_t last)
{
  if (last < first) {return 0;}
  return std::distance(frames.lower_bound(first), frames.upper_bound(last));
}

inline std::int64_t fresh_frame_span(
  const CompletedFrames & frames, std::int64_t first, std::int64_t last)
{
  if (last < first) {return 0;}
  const auto begin = frames.lower_bound(first);
  const auto end = frames.upper_bound(last);
  return begin == end ? 0 : std::prev(end)->first - begin->first;
}

inline bool saw_boxes(const CompletedFrames & frames, std::int64_t first, std::int64_t last)
{
  if (last < first) {return false;}
  return std::any_of(frames.lower_bound(first), frames.upper_bound(last),
    [](const auto & entry) {return entry.second.has_boxes;});
}

inline ObservationDecision observation_decision(
  double elapsed, double minimum, double maximum, std::size_t frames, std::size_t required)
{
  if (elapsed >= minimum && frames >= required) {return ObservationDecision::complete;}
  return elapsed >= maximum ? ObservationDecision::timeout : ObservationDecision::waiting;
}

inline double scan_arc(double start, const std::vector<double> & headings, bool full)
{
  if (headings.size() < 2) {return 0.;}
  double ccw = 0., cw = 0.;
  for (const auto heading : headings) {
    const auto delta = std::remainder(heading - start, kTurn);
    if (std::abs(delta) < .06) {continue;}
    ccw = std::max(ccw, delta < 0. ? delta + kTurn : delta);
    cw = std::max(cw, delta > 0. ? kTurn - delta : -delta);
  }
  const double length = full ? kTurn : std::min(kTurn, std::min(ccw, cw) + .20);
  return ccw <= cw ? length : -length;
}

inline bool sector_observed(
  const CompletedFrames & frames, std::int64_t start, std::int64_t end,
  double heading, std::size_t required)
{
  // A sample near the planned center, or samples on both sides, are
  // required. Samples beyond 20 degrees do not count toward this sector.
  bool left = false, right = false, centered = false;
  std::size_t count = 0;
  for (auto it = frames.lower_bound(start); it != frames.end() && it->first <= end; ++it) {
    if (!it->second.yaw) {continue;}
    const auto delta = std::remainder(*it->second.yaw - heading, kTurn);
    if (std::abs(delta) > .34906585) {continue;}
    ++count;
    centered |= std::abs(delta) <= .06;
    left |= delta <= 0.;
    right |= delta >= 0.;
  }
  return count >= required && (centered || (left && right));
}

}  // namespace warehouse_search
