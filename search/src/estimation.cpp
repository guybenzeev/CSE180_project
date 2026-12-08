#include "search/perception.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace warehouse_search
{
namespace
{
using Vector = std::array<double, 2>;
using Matrix = std::array<Vector, 2>;

constexpr double kMapFloor = .01;
constexpr double kDepthFloor = .02;
constexpr double kRadialResidual = .26;
constexpr double kPixelResidual = 8.;
constexpr double kClippedPixelResidual = 15.;
constexpr double kMissingProjectionResidual = .50;

double square(double value) {return value * value;}

Vector multiply(const CovarianceXY & matrix, const Vector & vector)
{
  return {matrix.xx * vector[0] + matrix.xy * vector[1],
    matrix.xy * vector[0] + matrix.yy * vector[1]};
}

Vector solve(const CovarianceXY & matrix, const Vector & rhs)
{
  const double l00 = std::sqrt(matrix.xx);
  const double l10 = matrix.xy / l00;
  const double l11 = std::sqrt(std::fma(-l10, l10, matrix.yy));
  const double y0 = rhs[0] / l00;
  const double y1 = (rhs[1] - l10 * y0) / l11;
  const double x1 = y1 / l11;
  return {(y0 - l10 * x1) / l00, x1};
}

CovarianceXY inverse(const CovarianceXY & matrix)
{
  const auto x = solve(matrix, {1., 0.});
  const auto y = solve(matrix, {0., 1.});
  return {x[0], (x[1] + y[0]) / 2., y[1]};
}

CovarianceXY add(CovarianceXY a, CovarianceXY b)
{
  return {a.xx + b.xx, a.xy + b.xy, a.yy + b.yy};
}

CovarianceXY mean_information(const ViewpointEstimate & view)
{
  const double count = view.observations;
  return {view.information.xx / count, view.information.xy / count, view.information.yy / count};
}

CovarianceXY transform(const Matrix & matrix, const CovarianceXY & covariance)
{
  const auto a = multiply(covariance, matrix[0]);
  const auto b = multiply(covariance, matrix[1]);
  return {matrix[0][0] * a[0] + matrix[0][1] * a[1],
    matrix[0][0] * b[0] + matrix[0][1] * b[1], matrix[1][0] * b[0] + matrix[1][1] * b[1]};
}

void fuse_position(Track & track, const Vector & position, const CovarianceXY & covariance)
{
  if (!track.covariance) {
    track.mean.x = position[0];
    track.mean.y = position[1];
    track.covariance = covariance;
    return;
  }

  const auto & prior = *track.covariance;
  const CovarianceXY innovation{prior.xx + covariance.xx, prior.xy + covariance.xy,
    prior.yy + covariance.yy};
  const Matrix gain{solve(innovation, {prior.xx, prior.xy}),
    solve(innovation, {prior.xy, prior.yy})};
  const double dx = position[0] - track.mean.x;
  const double dy = position[1] - track.mean.y;
  track.mean.x += gain[0][0] * dx + gain[0][1] * dy;
  track.mean.y += gain[1][0] * dx + gain[1][1] * dy;
  const Matrix complement{{{1. - gain[0][0], -gain[0][1]}, {-gain[1][0], 1. - gain[1][1]}}};
  const auto from_prior = transform(complement, prior);
  const auto from_measurement = transform(gain, covariance);
  track.covariance = CovarianceXY{from_prior.xx + from_measurement.xx,
    from_prior.xy + from_measurement.xy, from_prior.yy + from_measurement.yy};
}

std::optional<double> viewing_bearing(const Point3 & reference, const Point3 & camera)
{
  const double dx = reference.x - camera.x;
  const double dy = reference.y - camera.y;
  const bool valid_ray = std::isfinite(dx) && std::isfinite(dy) && (dx != 0. || dy != 0.);
  return valid_ray ? std::optional<double>(std::atan2(dy, dx)) : std::nullopt;
}

ViewpointEstimate & viewpoint_for(
  std::vector<ViewpointEstimate> & viewpoints, std::optional<double> bearing)
{
  const double pi = std::acos(-1.);
  double nearest = 25. * pi / 180.;
  auto group = viewpoints.end();
  for (auto candidate = viewpoints.begin(); candidate != viewpoints.end(); ++candidate) {
    if (bearing.has_value() != candidate->bearing.has_value()) {continue;}
    const double angle = bearing ?
      std::abs(std::remainder(*bearing - *candidate->bearing, 2. * pi)) : 0.;
    if (angle < nearest) {
      nearest = angle;
      group = candidate;
    }
  }
  if (group == viewpoints.end()) {
    viewpoints.push_back(ViewpointEstimate{bearing, {}, {}, 0});
    return viewpoints.back();
  }
  return *group;
}

void fuse_viewpoints(Track & track, const Observation & observation, const CovarianceXY & covariance)
{
  auto & group = viewpoint_for(
    track.viewpoints, viewing_bearing(observation.position, observation.camera_position));
  const auto information = inverse(covariance);
  const auto weighted_position = multiply(information, {observation.position.x, observation.position.y});
  group.information = add(group.information, information);
  group.information_position[0] += weighted_position[0];
  group.information_position[1] += weighted_position[1];
  ++group.observations;

  // The average information of the group counts as one equivalent observation.
  track.covariance.reset();
  for (const auto & view : track.viewpoints) {
    const auto center = solve(view.information, view.information_position);
    fuse_position(track, center, inverse(mean_information(view)));
  }
}
}  // namespace

bool HorizontalProjection::valid() const
{
  const auto finite = [](double value) {return std::isfinite(value);};
  return std::all_of(x.begin(), x.end(), finite) && std::all_of(y.begin(), y.end(), finite);
}

HorizontalProjection horizontal_projection(
  const CameraModel & camera, double u, double v, double depth,
  const std::array<double, 3> & map_x, const std::array<double, 3> & map_y)
{
  const auto project_row = [&](const std::array<double, 3> & row) {
      return std::array<double, 3>{row[0] * depth / camera.fx, row[1] * depth / camera.fy,
        row[0] * (u - camera.cx) / camera.fx + row[1] * (v - camera.cy) / camera.fy + row[2]};
    };
  return {project_row(map_x), project_row(map_y), camera.width, camera.height};
}

std::optional<HorizontalProjection> legacy_projection(
  const Observation & observation, std::size_t image_width, std::size_t image_height)
{
  const double dx = observation.position.x - observation.camera_position.x;
  const double dy = observation.position.y - observation.camera_position.y;
  const double range = std::hypot(dx, dy);
  if (!observation.depth.depth || !(*observation.depth.depth > 0.) || !(range > 0.) ||
    !(observation.projected_width > 0.) || !(observation.box.width > 0.))
  {
    return std::nullopt;
  }
  const double scale = observation.projected_width / observation.box.width;
  // The old format recorded neither the optical axes nor the projection pixel.
  // Use a level-camera approximation for the horizontal pixel derivative.
  return HorizontalProjection{{dy / range * scale, 0., dx / *observation.depth.depth},
    {-dx / range * scale, 0., dy / *observation.depth.depth}, image_width, image_height};
}

CovarianceXY measurement_covariance(const Observation & observation)
{
  if (!observation.projection || !observation.projection->valid()) {
    return {square(kMissingProjectionResidual), 0., square(kMissingProjectionResidual)};
  }
  const auto & projection = *observation.projection;
  const auto & box = observation.box;
  const bool clip_u = projection.image_width != 0 && (box.center_x - box.width / 2. <= 1. ||
    box.center_x + box.width / 2. >= projection.image_width - 1.);
  const bool clip_v = projection.image_height != 0 && (box.center_y - box.height / 2. <= 1. ||
    box.center_y + box.height / 2. >= projection.image_height - 1.);
  const auto & depth = observation.depth;
  const double selected = depth.total > 0 ?
    std::clamp(static_cast<double>(depth.selected_pixels) / depth.total, 0., 1.) : 1.;
  const double depth_gap = depth.depth ? depth.median - *depth.depth : 0.;
  const double disparity = std::isfinite(depth_gap) ? depth_gap : 0.;
  const double mad = std::isfinite(depth.selected_mad) ? depth.selected_mad : 0.;
  const double pixel_residual = (clip_u || clip_v) ? kClippedPixelResidual : kPixelResidual;
  const std::array<double, 3> variance{
    square(pixel_residual), square(pixel_residual),
    square(kDepthFloor) + square(1.4826 * mad) + selected * (1. - selected) * square(disparity)};
  CovarianceXY covariance{square(kMapFloor), 0., square(kMapFloor)};
  for (std::size_t i = 0; i < variance.size(); ++i) {
    covariance.xx += variance[i] * square(projection.x[i]);
    covariance.xy += variance[i] * projection.x[i] * projection.y[i];
    covariance.yy += variance[i] * square(projection.y[i]);
  }
  const double dx = observation.position.x - observation.camera_position.x;
  const double dy = observation.position.y - observation.camera_position.y;
  const double range = std::hypot(dx, dy);
  if (range > 0. && std::isfinite(range)) {
    const double x = dx / range * kRadialResidual;
    const double y = dy / range * kRadialResidual;
    covariance.xx += square(x);
    covariance.xy += x * y;
    covariance.yy += square(y);
  } else {
    covariance.xx += square(kRadialResidual);
    covariance.yy += square(kRadialResidual);
  }
  return covariance;
}

double transverse_uncertainty(const Observation & observation)
{
  const auto covariance = measurement_covariance(observation);
  const double dx = observation.position.x - observation.camera_position.x;
  const double dy = observation.position.y - observation.camera_position.y;
  const double range = std::hypot(dx, dy);
  if (!(range > 0.) || !std::isfinite(range)) {
    return std::sqrt(std::max(covariance.xx, covariance.yy));
  }
  const Vector tangent{-dy / range, dx / range};
  const auto product = multiply(covariance, tangent);
  return std::sqrt(std::max(0., tangent[0] * product[0] + tangent[1] * product[1]));
}

double major_axis_uncertainty(const CovarianceXY & covariance)
{
  return std::sqrt((covariance.xx + covariance.yy +
    std::hypot(covariance.xx - covariance.yy, 2. * covariance.xy)) / 2.);
}

double independent_pair_uncertainty(const CovarianceXY & first, const CovarianceXY & second)
{
  return major_axis_uncertainty(inverse(add(inverse(first), inverse(second))));
}

std::optional<GroupedUncertainty> grouped_uncertainty(
  const std::vector<const Observation *> & observations, const Point3 & reference)
{
  std::vector<ViewpointEstimate> groups;
  for (const auto * observation : observations) {
    const auto bearing = viewing_bearing(reference, observation->camera_position);
    if (!bearing) {continue;}
    auto & group = viewpoint_for(groups, bearing);
    group.information = add(group.information, inverse(measurement_covariance(*observation)));
    ++group.observations;
  }
  if (groups.empty()) {return std::nullopt;}
  CovarianceXY information{};
  for (const auto & group : groups) {information = add(information, mean_information(group));}
  return GroupedUncertainty{inverse(information), groups.size()};
}

void update_position(Track & track, const Observation & observation, Estimation estimation)
{
  const auto covariance = measurement_covariance(observation);
  if (estimation == Estimation::viewpoint_kalman) {
    fuse_viewpoints(track, observation, covariance);
  } else {
    fuse_position(track, {observation.position.x, observation.position.y}, covariance);
  }
}

Estimation parse_estimation(const std::string & name)
{
  if (name == "average") {return Estimation::average;}
  if (name == "kalman") {return Estimation::kalman;}
  if (name == "viewpoint_kalman") {return Estimation::viewpoint_kalman;}
  throw std::invalid_argument("estimation must be average, kalman, or viewpoint_kalman");
}
}  // namespace warehouse_search
