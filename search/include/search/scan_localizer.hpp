#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

namespace warehouse_search
{

struct Pose2
{
  double x{};
  double y{};
  double yaw{};
};

struct Point2
{
  double x{};
  double y{};
};

Pose2 compose(const Pose2 & first, const Pose2 & second);
Pose2 inverse(const Pose2 & pose);

// Removes the fixed distortion of a SLAM map from a map-aligned robot pose.
// Coefficients are three rows (x, y, yaw) over 1, x, y, x^2, x*y, y^2.
using MapCalibration = std::array<double, 18>;
Pose2 calibrate_pose(const Pose2 & pose, const MapCalibration & coefficients);

// Distance in metres from any map point to the closest occupied cell.
class DistanceField
{
public:
  // Cells are row-major from the map origin. Origin yaw must be zero.
  DistanceField(
    const std::vector<bool> & occupied, std::size_t width, std::size_t height,
    double resolution, double origin_x, double origin_y);

  struct Sample
  {
    double distance{};
    double dx{};
    double dy{};
  };
  // Points outside the map have no gradient and a large distance.
  Sample at(double x, double y) const;

private:
  std::size_t width_, height_;
  double resolution_, origin_x_, origin_y_;
  std::vector<float> distance_;
};

// Tracks map -> odom by aligning each laser scan with the occupancy map.
// AMCL seeds the first estimate and stays available as a recovery hypothesis.
// Between scans the estimate follows odometry, with a narrow prior that holds
// directions a scan cannot observe, such as along a uniform aisle.
class ScanLocalizer
{
public:
  explicit ScanLocalizer(DistanceField field);

  // odom: base pose in odom at the scan stamp. amcl: AMCL's map -> odom.
  // points: scan endpoints in the base frame. Returns false on unusable input.
  bool update(
    std::int64_t stamp, const Pose2 & odom, const Pose2 & amcl, const std::vector<Point2> & points);

  // map -> odom from the scan closest to stamp, within tolerance_ns.
  std::optional<Pose2> correction(std::int64_t stamp, std::int64_t tolerance_ns) const;
  std::int64_t latest_stamp() const;
  // Mean per-beam agreement with the map in [0, 1] after the last update.
  double score() const {return score_;}
  std::size_t recoveries() const {return recoveries_;}

private:
  Pose2 align(
    const Pose2 & seed, const std::vector<Point2> & points,
    const std::array<double, 3> & prior_sigma, double capture_m, int iterations) const;
  double agreement(const Pose2 & pose, const std::vector<Point2> & points) const;

  DistanceField field_;
  std::map<std::int64_t, Pose2> history_;
  double score_{};
  std::size_t updates_{};
  std::size_t recoveries_{};
};

}  // namespace warehouse_search
