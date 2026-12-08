#include "search/scan_localizer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace warehouse_search
{
namespace
{
constexpr double kOutsideDistance = 2.0;
constexpr std::size_t kMinimumPoints = 30;
constexpr std::size_t kHistory = 600;

// Exact squared Euclidean distance transform of one row or column
// (Felzenszwalb and Huttenlocher, lower envelope of parabolas).
void transform_line(std::vector<double> & f)
{
  const int n = static_cast<int>(f.size());
  std::vector<int> vertex(n);
  std::vector<double> boundary(n + 1), result(n);
  const double infinity = std::numeric_limits<double>::infinity();
  int k = 0;
  boundary[0] = -infinity;
  boundary[1] = infinity;
  for (int q = 1; q < n; ++q) {
    const auto crossing = [&](int p) {
        return ((f[q] + static_cast<double>(q) * q) - (f[p] + static_cast<double>(p) * p)) /
               (2.0 * (q - p));
      };
    double s = crossing(vertex[k]);
    while (s <= boundary[k]) {s = crossing(vertex[--k]);}
    vertex[++k] = q;
    boundary[k] = s;
    boundary[k + 1] = infinity;
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (boundary[k + 1] < q) {++k;}
    result[q] = static_cast<double>(q - vertex[k]) * (q - vertex[k]) + f[vertex[k]];
  }
  f = std::move(result);
}

// Solves the symmetric positive definite system A x = b by Cramer's rule.
std::array<double, 3> solve(const std::array<std::array<double, 3>, 3> & a,
  const std::array<double, 3> & b)
{
  const auto determinant = [](const auto & m) {
      return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
             m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
             m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    };
  const double scale = determinant(a);
  std::array<double, 3> result{};
  for (std::size_t column = 0; column < 3; ++column) {
    auto replaced = a;
    for (std::size_t row = 0; row < 3; ++row) {replaced[row][column] = b[row];}
    result[column] = determinant(replaced) / scale;
  }
  return result;
}
}  // namespace

Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y,
    std::remainder(a.yaw + b.yaw, 2.0 * std::acos(-1.0))};
}

Pose2 inverse(const Pose2 & p)
{
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  return {-c * p.x - s * p.y, s * p.x - c * p.y, -p.yaw};
}

Pose2 calibrate_pose(const Pose2 & pose, const MapCalibration & coefficients)
{
  const std::array<double, 6> terms{
    1.0, pose.x, pose.y, pose.x * pose.x, pose.x * pose.y, pose.y * pose.y};
  std::array<double, 3> offset{};
  for (std::size_t i = 0; i < coefficients.size(); ++i) {
    offset[i / 6] += coefficients[i] * terms[i % 6];
  }
  // Bound extrapolation away from the surveyed route.
  return {pose.x - std::clamp(offset[0], -.3, .3), pose.y - std::clamp(offset[1], -.3, .3),
    pose.yaw - std::clamp(offset[2], -.02, .02)};
}

DistanceField::DistanceField(
  const std::vector<bool> & occupied, std::size_t width, std::size_t height,
  double resolution, double origin_x, double origin_y)
: width_(width), height_(height), resolution_(resolution), origin_x_(origin_x), origin_y_(origin_y)
{
  if (width < 4 || height < 4 || occupied.size() != width * height ||
    !std::isfinite(resolution) || resolution <= 0.0 ||
    std::find(occupied.begin(), occupied.end(), true) == occupied.end())
  {
    throw std::invalid_argument("invalid occupancy map for scan localization");
  }
  const double far = static_cast<double>(width * width + height * height);
  std::vector<double> cells(occupied.size());
  for (std::size_t i = 0; i < cells.size(); ++i) {cells[i] = occupied[i] ? 0.0 : far;}
  std::vector<double> line(height);
  for (std::size_t x = 0; x < width; ++x) {
    for (std::size_t y = 0; y < height; ++y) {line[y] = cells[y * width + x];}
    transform_line(line);
    for (std::size_t y = 0; y < height; ++y) {cells[y * width + x] = line[y];}
  }
  line.resize(width);
  distance_.resize(cells.size());
  for (std::size_t y = 0; y < height; ++y) {
    std::copy_n(cells.begin() + y * width, width, line.begin());
    transform_line(line);
    for (std::size_t x = 0; x < width; ++x) {
      distance_[y * width + x] = static_cast<float>(std::sqrt(line[x]) * resolution);
    }
  }
}

DistanceField::Sample DistanceField::at(double x, double y) const
{
  // Distances are stored at cell centers.
  const double u = (x - origin_x_) / resolution_ - 0.5;
  const double v = (y - origin_y_) / resolution_ - 0.5;
  if (!(u >= 1.0 && v >= 1.0 && u < width_ - 2.0 && v < height_ - 2.0)) {
    return {kOutsideDistance, 0.0, 0.0};
  }
  const auto value = [this](double a, double b) {
      const auto i = static_cast<std::size_t>(a), j = static_cast<std::size_t>(b);
      const double s = a - i, t = b - j;
      const float * cell = &distance_[j * width_ + i];
      return (1.0 - t) * ((1.0 - s) * cell[0] + s * cell[1]) +
             t * ((1.0 - s) * cell[width_] + s * cell[width_ + 1]);
    };
  return {value(u, v),
    (value(u + 1.0, v) - value(u - 1.0, v)) / (2.0 * resolution_),
    (value(u, v + 1.0) - value(u, v - 1.0)) / (2.0 * resolution_)};
}

ScanLocalizer::ScanLocalizer(DistanceField field)
: field_(std::move(field)) {}

Pose2 ScanLocalizer::align(
  const Pose2 & seed, const std::vector<Point2> & points,
  const std::array<double, 3> & prior_sigma, double capture_m, int iterations) const
{
  // Robust Gauss-Newton on the distance field. Neighboring beams hit the same
  // surface, so a scan counts as at most 60 independent 5 cm measurements.
  const double information = std::min(1.0, 60.0 / points.size()) / (.05 * .05);
  Pose2 pose = seed;
  for (int iteration = 0; iteration < iterations; ++iteration) {
    const double width = std::max(.1, capture_m * std::pow(.75, iteration));
    const std::array<double, 3> offset{pose.x - seed.x, pose.y - seed.y,
      std::remainder(pose.yaw - seed.yaw, 2.0 * std::acos(-1.0))};
    std::array<std::array<double, 3>, 3> a{};
    std::array<double, 3> b{};
    for (std::size_t i = 0; i < 3; ++i) {
      const double prior = 1.0 / (prior_sigma[i] * prior_sigma[i]);
      a[i][i] = prior;
      b[i] = -prior * offset[i];
    }
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    for (const auto & point : points) {
      const double rx = c * point.x - s * point.y, ry = s * point.x + c * point.y;
      const auto sample = field_.at(pose.x + rx, pose.y + ry);
      const double ratio = sample.distance / width;
      const double weight = information / std::pow(1.0 + ratio * ratio, 2);
      const std::array<double, 3> j{sample.dx, sample.dy, rx * sample.dy - ry * sample.dx};
      for (std::size_t row = 0; row < 3; ++row) {
        b[row] -= weight * j[row] * sample.distance;
        for (std::size_t column = 0; column < 3; ++column) {
          a[row][column] += weight * j[row] * j[column];
        }
      }
    }
    const auto step = solve(a, b);
    pose.x += std::clamp(step[0], -.2, .2);
    pose.y += std::clamp(step[1], -.2, .2);
    pose.yaw += std::clamp(step[2], -.1, .1);
    if (width <= .1 && std::abs(step[0]) + std::abs(step[1]) + std::abs(step[2]) < 2e-4) {break;}
  }
  return pose;
}

double ScanLocalizer::agreement(const Pose2 & pose, const std::vector<Point2> & points) const
{
  double total = 0.0;
  for (const auto & point : points) {
    const auto world = compose(pose, {point.x, point.y, 0.0});
    total += 1.0 / (1.0 + std::pow(field_.at(world.x, world.y).distance / .1, 2));
  }
  return total / points.size();
}

bool ScanLocalizer::update(
  std::int64_t stamp, const Pose2 & odom, const Pose2 & amcl, const std::vector<Point2> & points)
{
  if (points.size() < kMinimumPoints || (!history_.empty() && stamp <= latest_stamp())) {
    return false;
  }
  const auto from_amcl = [&]() {
      return align(compose(amcl, odom), points, {.5, .5, .1}, .4, 25);
    };
  Pose2 pose;
  if (history_.empty()) {
    pose = from_amcl();
    score_ = agreement(pose, points);
  } else {
    pose = align(compose(history_.rbegin()->second, odom), points, {.02, .02, .01}, .2, 8);
    score_ = agreement(pose, points);
    // Recover from a bad seed or a lost track only on clearly better evidence.
    if (updates_ % 10 == 0) {
      const auto candidate = from_amcl();
      const auto score = agreement(candidate, points);
      if (score > score_ + .05) {
        pose = candidate;
        score_ = score;
        ++recoveries_;
      }
    }
  }
  ++updates_;
  history_.emplace(stamp, compose(pose, inverse(odom)));
  if (history_.size() > kHistory) {history_.erase(history_.begin());}
  return true;
}

std::optional<Pose2> ScanLocalizer::correction(
  std::int64_t stamp, std::int64_t tolerance_ns) const
{
  if (history_.empty()) {return std::nullopt;}
  auto match = history_.lower_bound(stamp);
  if (match == history_.end() ||
    (match != history_.begin() && stamp - std::prev(match)->first <= match->first - stamp))
  {
    --match;
  }
  return std::abs(match->first - stamp) <= tolerance_ns ?
         std::optional<Pose2>(match->second) : std::nullopt;
}

std::int64_t ScanLocalizer::latest_stamp() const
{
  return history_.empty() ? 0 : history_.rbegin()->first;
}

}  // namespace warehouse_search
