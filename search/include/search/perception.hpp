#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace warehouse_search
{

struct BoundingBox
{
  double center_x{};
  double center_y{};
  double width{};
  double height{};
};

struct PixelRegion
{
  int left{};
  int top{};
  int right{};   // exclusive
  int bottom{};  // exclusive
};

struct CameraModel
{
  double fx{};
  double fy{};
  double cx{};
  double cy{};
  std::size_t width{};
  std::size_t height{};

  bool valid() const;
};

struct Point3
{
  double x{};
  double y{};
  double z{};
};

struct MapBounds
{
  double x;
  double y;
  double yaw;
  double width_m;
  double height_m;

  bool valid() const;
  bool contains(const Point3 & point) const;
};

struct DepthQuality
{
  std::size_t valid{};
  std::size_t total{};
  double median{};
  double mad{};
  std::size_t selected_pixels{};
  double selected_mad{};
  std::optional<double> depth;
};

struct HorizontalProjection
{
  // First two rows of R J, in metres per pixel, pixel and metre respectively.
  std::array<double, 3> x{};
  std::array<double, 3> y{};
  std::size_t image_width{};
  std::size_t image_height{};

  bool valid() const;
};

struct CovarianceXY
{
  double xx{};
  double xy{};
  double yy{};
};

struct Observation
{
  Point3 position;
  std::int64_t stamp{};
  double confidence{};
  BoundingBox box;
  DepthQuality depth;
  Point3 camera_position;
  double projected_width{};
  double projected_height{};
  std::optional<HorizontalProjection> projection{};
  std::size_t frame_ordinal{};
};

enum class Weighting {uniform, depth_quality, depth_confidence};
enum class Estimation {average, kalman, viewpoint_kalman};
enum class ViewpointAssessment
{
  legacy, angular, angular_lateral, uncertainty_lateral, resolved_lateral, resolved
};
enum class SingleViewAssessment {optical_depth, range, uncertainty, range_uncertainty};
enum class AngularUncertainty {none, pair, grouped};

struct EvidenceConfirmation
{
  bool enabled{};
  std::size_t strong_count{2};
  double minimum_confidence{.55};
  double persistent_confidence{.65};
  double strong_confidence{.75};
  double consistency_m{.35};
  double strong_consistency_m{.22};
  double low_body_point_m{.50};
  double short_box_m{.95};
  double single_view_strong_max_depth_m{1000.};
  double single_view_max_projected_height_m{1000.};
  SingleViewAssessment single_view_assessment{SingleViewAssessment::optical_depth};
  AngularUncertainty angular_uncertainty{AngularUncertainty::none};
};

struct SecondarySuppression
{
  bool enabled{};
  double neighborhood_m{.80};
  std::size_t established_quality_support{20};
  std::size_t nearby_quality_support{15};
  double maximum_support_ratio{.15};
  std::size_t distinct_simultaneous_frames{2};
  std::size_t independent_bearings{2};
  double bearing_separation_rad{.6108652381980153};  // 35 degrees
  double lateral_uncertainty_pixels{};  // Zero retains the fixed neighborhood.
  double maximum_neighborhood_m{1.0};
  double maximum_radial_offset_m{.30};
};

struct TrackingOptions
{
  std::size_t confirmation_count{2};
  bool baseline{};
  Weighting weighting{Weighting::uniform};
  std::size_t minimum_views{1};
  std::size_t separation_frames{1};
  std::size_t separation_hold_frames{4};
  double surface_to_center_fraction{};
  std::size_t revisable_fragment_evidence{};
  EvidenceConfirmation confirmation{};
  SecondarySuppression suppression{};
  ViewpointAssessment viewpoint_assessment{ViewpointAssessment::legacy};
  Estimation estimation{Estimation::average};
};

struct ViewpointEstimate
{
  std::optional<double> bearing;
  CovarianceXY information;
  std::array<double, 2> information_position{};
  std::size_t observations{};
};

struct GroupedUncertainty
{
  CovarianceXY covariance;
  std::size_t groups;
};

struct Track
{
  std::size_t id{};
  Point3 mean;
  std::size_t observations{};
  std::map<std::int64_t, Observation> evidence;
  double weight{};
  std::vector<Point3> merge_anchors;
  std::vector<std::size_t> members;
  std::unordered_map<std::size_t, std::set<std::int64_t>> simultaneous;
  std::optional<CovarianceXY> covariance;
  std::vector<ViewpointEstimate> viewpoints;
};

struct MergeAssessment
{
  double distance{};
  double greatest_fragment_distance{};
  std::size_t simultaneous_frames{};
  std::size_t later_frames{};
  const char * verdict{"eligible"};
  bool eligible{true};
};

enum class TrackClassification {tentative, confirmed, suppressed};

struct ClassificationAssessment
{
  TrackClassification classification{TrackClassification::tentative};
  std::optional<std::size_t> influenced_by;
  double neighbor_distance{};
  double evaluation_radius{};
  double support_ratio{};
  std::size_t quality_support{};
  std::size_t neighbor_quality_support{};
  std::size_t independent_bearings{};
  std::size_t simultaneous_frames{};
  const char * reason{"confirmation_evidence"};
};

struct ConfirmationEvidence
{
  std::vector<const Observation *> qualifying;
  std::vector<const Observation *> viewpoints;
  const char * geometry{"none"};
};

std::optional<PixelRegion> central_region(
  const BoundingBox & box, std::size_t image_width, std::size_t image_height,
  double central_fraction);

std::optional<double> median_depth(
  const std::vector<float> & image, std::size_t width, std::size_t height,
  const PixelRegion & region, double min_depth, double max_depth,
  std::size_t minimum_pixels, double minimum_valid_fraction);

DepthQuality measure_depth(
  const std::vector<float> & image, std::size_t width, std::size_t height,
  const PixelRegion & region, double min_depth, double max_depth,
  std::size_t minimum_pixels, double minimum_valid_fraction, bool foreground);

std::optional<Point3> project_pixel(
  double u, double v, double depth, const CameraModel & camera);

HorizontalProjection horizontal_projection(
  const CameraModel & camera, double u, double v, double depth,
  const std::array<double, 3> & map_x, const std::array<double, 3> & map_y);

std::optional<HorizontalProjection> legacy_projection(
  const Observation & observation, std::size_t image_width, std::size_t image_height);

CovarianceXY measurement_covariance(const Observation & observation);
double transverse_uncertainty(const Observation & observation);
double major_axis_uncertainty(const CovarianceXY & covariance);
double independent_pair_uncertainty(const CovarianceXY & first, const CovarianceXY & second);
std::optional<GroupedUncertainty> grouped_uncertainty(
  const std::vector<const Observation *> & observations, const Point3 & reference);

void update_position(Track & track, const Observation & observation, Estimation estimation);

bool valid_person_point(const Point3 & point, double max_height);

std::optional<std::size_t> closest_timestamp(
  const std::vector<std::int64_t> & stamps_ns, std::int64_t target_ns,
  std::int64_t tolerance_ns);

class TrackStore
{
public:
  explicit TrackStore(double merge_distance = 0.6, std::size_t confirmation_count = 2);
  TrackStore(double merge_distance, TrackingOptions options);

  void add_frame(
    std::int64_t timestamp, const std::vector<Observation> & observations,
    std::ostream * trace = nullptr);
  void consolidate(std::ostream * trace = nullptr, std::int64_t stamp = 0);
  void set_map_bounds(const MapBounds & bounds);
  bool is_confirmed(const Track & track) const;
  ClassificationAssessment classify(const Track & track) const;
  std::vector<ClassificationAssessment> classify_all() const;
  MergeAssessment assess_merge(const Track & first, const Track & second) const;
  void write_merge_diagnostics(std::ostream & out, std::int64_t stamp) const;
  void write_confirmation_diagnostics(
    std::ostream & out, const Track & track, std::int64_t stamp) const;
  const std::vector<Track> & all() const {return tracks_;}
  const std::vector<std::size_t> & retired_ids() const {return retired_ids_;}
  bool uses_measurement_uncertainty() const
  {
    return options_.estimation != Estimation::average ||
           options_.viewpoint_assessment == ViewpointAssessment::uncertainty_lateral ||
           options_.viewpoint_assessment == ViewpointAssessment::resolved_lateral ||
           options_.viewpoint_assessment == ViewpointAssessment::resolved ||
           options_.confirmation.single_view_assessment == SingleViewAssessment::uncertainty ||
           options_.confirmation.single_view_assessment == SingleViewAssessment::range_uncertainty ||
           options_.confirmation.angular_uncertainty != AngularUncertainty::none;
  }

private:
  void update(Track & track, const Observation & observation);
  std::size_t start(const Observation & observation);
  double weight(const Observation & observation) const;
  const char * confirmation_reason(
    const Track & track, ConfirmationEvidence * details = nullptr) const;
  double merge_distance_;
  TrackingOptions options_;
  std::optional<MapBounds> map_bounds_;
  std::size_t next_id_{0};
  std::vector<Track> tracks_;
  std::vector<std::size_t> retired_ids_;
  std::unordered_set<std::int64_t> processed_;
};

Weighting parse_weighting(const std::string & name);
Estimation parse_estimation(const std::string & name);
ViewpointAssessment parse_viewpoint_assessment(const std::string & name);
SingleViewAssessment parse_single_view_assessment(const std::string & name);
AngularUncertainty parse_angular_uncertainty(const std::string & name);
void write_observation(std::ostream & output, const Observation & observation);
bool read_observation(std::istream & input, Observation & observation);

}  // namespace warehouse_search
