#include "search/demo_waypoints.hpp"
#include "search/perception.hpp"
#include "search/runtime_waypoints.hpp"
#include "search/scan_localizer.hpp"
#include "search/scan_timing.hpp"
#include "search/track_markers.hpp"
#include "search/waypoints.hpp"

#include <navigation/navigation.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/spin.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <deque>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace warehouse_search
{
namespace
{

using namespace std::chrono_literals;
using SteadyClock = std::chrono::steady_clock;
volatile std::sig_atomic_t shutdown_requested = 0;

void stop_on_signal(int)
{
  shutdown_requested = 1;
}

std::int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

geometry_msgs::msg::Quaternion yaw_quaternion(double yaw)
{
  geometry_msgs::msg::Quaternion result;
  result.z = std::sin(yaw * 0.5);
  result.w = std::cos(yaw * 0.5);
  return result;
}

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

Pose2 planar(const geometry_msgs::msg::Transform & transform)
{
  return {transform.translation.x, transform.translation.y, yaw_of(transform.rotation)};
}

std::uint32_t byte_swap(std::uint32_t value)
{
  return ((value & 0x000000ffU) << 24U) | ((value & 0x0000ff00U) << 8U) |
         ((value & 0x00ff0000U) >> 8U) | ((value & 0xff000000U) >> 24U);
}

std::optional<std::vector<float>> decode_depth(const sensor_msgs::msg::Image & image)
{
  if (image.encoding != "32FC1" || image.width == 0 || image.height == 0 ||
    image.step < image.width * sizeof(float) ||
    image.data.size() < static_cast<std::size_t>(image.step) * image.height)
  {
    return std::nullopt;
  }
  std::vector<float> output(static_cast<std::size_t>(image.width) * image.height);
  for (std::size_t row = 0; row < image.height; ++row) {
    for (std::size_t column = 0; column < image.width; ++column) {
      std::uint32_t bits{};
      std::memcpy(&bits, image.data.data() + row * image.step + column * sizeof(float), sizeof(bits));
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
      if (image.is_bigendian != 0) {bits = byte_swap(bits);}
#else
      if (image.is_bigendian == 0) {bits = byte_swap(bits);}
#endif
      std::memcpy(&output[row * image.width + column], &bits, sizeof(bits));
    }
  }
  return output;
}

}  // namespace

class SearchNode : public rclcpp::Node
{
public:
  SearchNode()
  : Node("warehouse_search"), tracks_(make_track_store()),
    tf_buffer_(get_clock()), tf_listener_(tf_buffer_, this, false)
  {
    autonomous_ = declare_parameter("autonomous", false);
    depth_tolerance_ns_ = static_cast<std::int64_t>(
      bounded_parameter("depth_tolerance_sec", 0.0, 0.0, 0.05) * 1e9);
    depth_buffer_ns_ = static_cast<std::int64_t>(
      bounded_parameter("depth_buffer_sec", 2.0, 0.5, 8.0) * 1e9);
    pending_timeout_ = std::chrono::duration<double>(
      bounded_parameter("pending_timeout_sec", 2.0, 0.2, 8.0));
    central_fraction_ = bounded_parameter("central_box_fraction", 0.5, 0.01, 1.0);
    const auto pixels = declare_parameter("min_valid_depth_pixels", 20);
    if (pixels < 1) {throw std::invalid_argument("min_valid_depth_pixels must be positive");}
    min_valid_pixels_ = static_cast<std::size_t>(pixels);
    min_valid_fraction_ = bounded_parameter("min_valid_depth_fraction", 0.25, 0.0, 1.0);
    min_depth_ = bounded_parameter("min_depth_m", 0.3, 0.001, 100.0);
    max_depth_ = bounded_parameter("max_depth_m", 100.0, min_depth_ + 0.001, 1000.0);
    const auto method = declare_parameter("depth_method", std::string("median"));
    if (method != "median" && method != "foreground") {
      throw std::invalid_argument("depth_method must be median or foreground");
    }
    foreground_depth_ = method == "foreground";
    const auto diagnostics = declare_parameter("observation_log", std::string());
    if (!diagnostics.empty()) {
      observation_log_.open(diagnostics, std::ios::out | std::ios::app);
      if (!observation_log_) {
        throw std::runtime_error("could not open observation_log: " + diagnostics);
      }
      observation_log_ << std::setprecision(17) << "# warehouse-observations-v1 max_depth="
                       << max_depth_ << " depth_method=" << method << '\n';
    }
    const auto merge_path = declare_parameter("merge_diagnostic_log", std::string());
    if (!merge_path.empty()) {
      if (merge_path == diagnostics) {
        throw std::invalid_argument("merge_diagnostic_log must differ from observation_log");
      }
      merge_log_.open(merge_path, std::ios::out | std::ios::app);
      if (!merge_log_) {throw std::runtime_error("could not open merge_diagnostic_log: " + merge_path);}
      merge_log_ << "# warehouse-merge-audit-v1\n" << std::setprecision(9);
      log_phases_ = true;
    }
    max_person_height_ = bounded_parameter("max_person_height_m", 2.3, 1.0, 10.0);
    dwell_seconds_ = bounded_parameter("observation_dwell_sec", 2.0, 0.1, 30.0);
    settling_seconds_ = bounded_parameter("settling_sec", 0.3, 0.0, 5.0);
    const auto frames = declare_parameter("fresh_observation_frames", 0);
    if (frames < 0 || frames > 30) {throw std::invalid_argument("invalid fresh observation count");}
    fresh_required_ = static_cast<std::size_t>(frames);
    minimum_frame_span_ns_ = static_cast<std::int64_t>(
      bounded_parameter("minimum_fresh_frame_span_sec", 0., 0., 5.) * 1e9);
    minimum_dwell_ = bounded_parameter("minimum_dwell_sec", .5, 0., 30.);
    maximum_dwell_ = bounded_parameter("maximum_dwell_sec", 1.5, minimum_dwell_, 30.);
    person_dwell_ = bounded_parameter("person_dwell_sec", 0., 0., maximum_dwell_);
    sweep_drain_ = bounded_parameter("sweep_drain_sec", .65, 0., 5.);
    scan_mode_ = declare_parameter("scan_mode", std::string("stationary"));
    route_plan_ = declare_parameter("route_plan", std::string("original"));
    if (route_plan_ != "original" && route_plan_ != "time65" && route_plan_ != "demo_optimized") {
      throw std::invalid_argument("route_plan must be original, time65, or demo_optimized");
    }
    if (scan_mode_ != "stationary" && scan_mode_ != "partial" && scan_mode_ != "full") {
      throw std::invalid_argument("scan_mode must be stationary, partial, or full");
    }
    waypoint_limit_ = declare_parameter("waypoint_limit", -1);
    navigation_retries_ = declare_parameter("navigation_retries", 1);
    if (waypoint_limit_ < -1 || navigation_retries_ < 0 || navigation_retries_ > 3) {
      throw std::invalid_argument("invalid waypoint limit or navigation retries");
    }

    const auto detection_topic = declare_parameter("detection_topic", "/person_detections");
    const auto depth_topic = declare_parameter("depth_topic", "/rgbd_camera/depth_image");
    const auto camera_info_topic = declare_parameter("camera_info_topic", "/rgbd_camera/camera_info");
    const auto marker_topic = declare_parameter("marker_topic", "/found_people");

    auto sensor_qos = rclcpp::SensorDataQoS();
    detection_subscription_ = create_subscription<vision_msgs::msg::Detection2DArray>(
      detection_topic, rclcpp::QoS(10).reliable(),
      [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (finished_) {return;}
        ++detection_arrays_;
        const auto stamp = stamp_ns(message->header.stamp);
        if (stamp <= 0 || message->header.frame_id.empty()) {
          ++input_failures_;
          return;
        }
        if (message->detections.empty()) {
          record_completion(message->header, false);
          return;
        }
        ++nonempty_arrays_;
        if (processed_frames_.count(stamp) ||
          std::any_of(pending_.begin(), pending_.end(), [stamp](const auto & item) {
            return stamp_ns(item.message->header.stamp) == stamp;
          }))
        {
          return;
        }
        if (pending_.size() == 32) {
          pending_.pop_front();
          ++queue_drops_;
        }
        pending_.push_back({std::move(message), SteadyClock::now(), nullptr});
      });
    depth_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      depth_topic, sensor_qos,
      [this](sensor_msgs::msg::Image::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto stamp = stamp_ns(message->header.stamp);
        if (stamp <= 0 || finished_) {return;}
        depth_buffer_.insert_or_assign(stamp, std::move(message));
        const auto cutoff = depth_buffer_.rbegin()->first - depth_buffer_ns_;
        depth_buffer_.erase(depth_buffer_.begin(), depth_buffer_.lower_bound(cutoff));
        while (depth_buffer_.size() > 100)
        {
          depth_buffer_.erase(depth_buffer_.begin());
        }
        processed_frames_.erase(processed_frames_.begin(), processed_frames_.lower_bound(
          depth_buffer_.begin()->first - depth_tolerance_ns_));
      });
    camera_info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic, sensor_qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        camera_info_ = std::move(message);
      });

    marker_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      marker_topic, rclcpp::QoS(1).reliable().transient_local());
    if (declare_parameter("validate_map_bounds", false)) {
      const auto map_topic = declare_parameter("map_topic", std::string("/map"));
      map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        map_topic, rclcpp::QoS(1).reliable().transient_local(),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
          const auto & info = message->info;
          const MapBounds bounds{info.origin.position.x, info.origin.position.y,
            yaw_of(info.origin.orientation), info.width * static_cast<double>(info.resolution),
            info.height * static_cast<double>(info.resolution)};
          if (message->header.frame_id != "map" || !bounds.valid()) {
            RCLCPP_WARN(get_logger(), "Ignoring invalid map bounds for track confirmation");
            return;
          }
          std::lock_guard<std::mutex> lock(mutex_);
          if (finished_) {return;}
          tracks_.set_map_bounds(bounds);
          map_bounds_received_ = true;
          RCLCPP_INFO(get_logger(), "Track confirmation uses %.2f x %.2f m map bounds",
            bounds.width_m, bounds.height_m);
          publish_markers();
        });
    }
    refine_pose_ = declare_parameter("pose_refinement", std::string("none"));
    if (refine_pose_ != "none" && refine_pose_ != "scan") {
      throw std::invalid_argument("pose_refinement must be none or scan");
    }
    const auto calibration = declare_parameter("map_calibration", std::vector<double>{});
    if (!calibration.empty()) {
      if (calibration.size() != 18 || refine_pose_ != "scan") {
        throw std::invalid_argument("map_calibration needs 18 values and scan pose refinement");
      }
      map_calibration_.emplace();
      std::copy(calibration.begin(), calibration.end(), map_calibration_->begin());
    }
    if (refine_pose_ == "scan") {
      occupancy_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", rclcpp::QoS(1).reliable().transient_local(),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
          std::lock_guard<std::mutex> lock(mutex_);
          if (localizer_) {return;}
          const auto & info = message->info;
          if (std::abs(yaw_of(info.origin.orientation)) > 1e-6) {
            RCLCPP_WARN(get_logger(), "Scan pose refinement needs an unrotated map; using AMCL poses");
            return;
          }
          std::vector<bool> occupied(message->data.size());
          std::transform(message->data.begin(), message->data.end(), occupied.begin(),
            [](auto cell) {return cell >= 65;});
          try {
            localizer_.emplace(DistanceField(occupied, info.width, info.height, info.resolution,
              info.origin.position.x, info.origin.position.y));
            RCLCPP_INFO(get_logger(), "Scan pose refinement ready");
          } catch (const std::invalid_argument & error) {
            RCLCPP_WARN(get_logger(), "Using AMCL poses: %s", error.what());
          }
        });
      scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", sensor_qos, [this](sensor_msgs::msg::LaserScan::ConstSharedPtr message) {
          std::lock_guard<std::mutex> lock(mutex_);
          scans_.push_back(std::move(message));
          if (scans_.size() > 20) {scans_.pop_front();}
          process_scans();
        });
      initial_pose_publisher_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", rclcpp::QoS(1).reliable());
    }
    publish_markers();
    processing_timer_ = create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&SearchNode::process_pending, this));

    RCLCPP_INFO(get_logger(),
      "Search perception ready (%s); %.3f s depth tolerance, %.1f s buffer",
      autonomous_ ? "autonomous mode" : "perception-only mode",
      static_cast<double>(depth_tolerance_ns_) / 1e9,
      static_cast<double>(depth_buffer_ns_) / 1e9);
    RCLCPP_INFO(get_logger(),
      "Scan config: mode=%s fixed_dwell=%.2f settle=%.2f fresh_frames=%zu min=%.2f max=%.2f person=%.2f",
      scan_mode_.c_str(), dwell_seconds_, settling_seconds_, fresh_required_,
      minimum_dwell_, maximum_dwell_, person_dwell_);
    status_timer_ = create_wall_timer(10s, [this]() {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!finished_) {log_perception();}
    });
    if (autonomous_) {
      amcl_state_ = create_client<lifecycle_msgs::srv::GetState>("/amcl/get_state");
      navigator_state_ = create_client<lifecycle_msgs::srv::GetState>("/bt_navigator/get_state");
      navigate_probe_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
        this, "navigate_to_pose");
      spin_probe_ = rclcpp_action::create_client<nav2_msgs::action::Spin>(this, "spin");
    }
  }

  void start_navigation()
  {
    if (autonomous_) {
      navigation_thread_ = std::thread([this]() {
        try {
          run_navigation();
        } catch (const std::exception & error) {
          RCLCPP_ERROR(get_logger(), "Navigation worker stopped: %s", error.what());
        }
      });
    }
  }

  void stop_navigation()
  {
    stopping_.store(true);
    if (navigation_thread_.joinable()) {
      navigation_thread_.join();
    }
  }

  ~SearchNode() override {stop_navigation();}

private:
  struct PendingDetection
  {
    vision_msgs::msg::Detection2DArray::ConstSharedPtr message;
    std::chrono::steady_clock::time_point received;
    sensor_msgs::msg::Image::ConstSharedPtr depth;
  };

  enum class Processing {complete, calibration, transform};

  double bounded_parameter(const std::string & name, double value, double low, double high)
  {
    const double result = declare_parameter(name, value);
    if (!std::isfinite(result) || result < low || result > high) {
      throw std::invalid_argument("invalid " + name);
    }
    return result;
  }

  sensor_msgs::msg::Image::ConstSharedPtr matching_depth(
    const PendingDetection & item) const
  {
    const auto stamp = stamp_ns(item.message->header.stamp);
    const auto exact = depth_buffer_.find(stamp);
    if (exact != depth_buffer_.end()) {return exact->second;}
    if (depth_tolerance_ns_ == 0 || SteadyClock::now() - item.received < 150ms) {return nullptr;}
    std::vector<std::int64_t> candidates;
    for (auto it = depth_buffer_.lower_bound(stamp - depth_tolerance_ns_);
      it != depth_buffer_.end() && it->first <= stamp + depth_tolerance_ns_; ++it)
    {
      candidates.push_back(it->first);
    }
    const auto match = closest_timestamp(candidates, stamp, depth_tolerance_ns_);
    return match ? depth_buffer_.at(candidates[*match]) : nullptr;
  }

  TrackStore make_track_store()
  {
    const double gate = declare_parameter("merge_distance_m", .6);
    const auto mode = declare_parameter("tracking_mode", std::string("frame"));
    const auto count = declare_parameter("confirmation_count", 2);
    const auto views = declare_parameter("minimum_views", 1);
    const auto separate = declare_parameter("separation_frames", 1);
    const auto hold = declare_parameter("separation_hold_frames", 4);
    const auto criterion = declare_parameter("confirmation_mode", std::string("count"));
    const auto strong_count = declare_parameter("strong_confirmation_count", 2);
    if (gate != .6 || (mode != "frame" && mode != "baseline") || count < 2 || views < 1) {
      throw std::invalid_argument("tracking requires a 0.6 m gate, valid mode, at least 2 observations "
        "and at least 1 view");
    }
    if (separate < 1 || hold < 0 || strong_count < 2 ||
      (criterion != "count" && criterion != "evidence"))
    {
      throw std::invalid_argument("invalid separation or confirmation policy");
    }
    TrackingOptions options{static_cast<std::size_t>(count), mode == "baseline",
      parse_weighting(declare_parameter("observation_weighting", std::string("uniform"))),
      static_cast<std::size_t>(views)};
    options.separation_frames = separate;
    options.separation_hold_frames = hold;
    options.viewpoint_assessment = parse_viewpoint_assessment(
      declare_parameter("viewpoint_assessment", std::string("legacy")));
    options.estimation = parse_estimation(
      declare_parameter("position_estimation", std::string("average")));
    options.surface_to_center_fraction = bounded_parameter(
      "surface_to_center_fraction", 0., 0., 1.);
    const auto revisable = declare_parameter("revisable_fragment_evidence", 0);
    if (revisable < 0) {throw std::invalid_argument("invalid revisable fragment evidence");}
    options.revisable_fragment_evidence = static_cast<std::size_t>(revisable);
    auto & evidence = options.confirmation;
    evidence.enabled = criterion == "evidence";
    evidence.strong_count = strong_count;
    evidence.minimum_confidence = bounded_parameter("confirmation_min_confidence", .55, 0., 1.);
    evidence.persistent_confidence = bounded_parameter(
      "confirmation_persistent_confidence", .65, evidence.minimum_confidence, 1.);
    evidence.strong_confidence = bounded_parameter(
      "confirmation_strong_confidence", .75, evidence.persistent_confidence, 1.);
    evidence.consistency_m = bounded_parameter("confirmation_consistency_m", .35, .01, gate);
    evidence.strong_consistency_m = bounded_parameter(
      "confirmation_strong_consistency_m", .22, .01, evidence.consistency_m);
    evidence.low_body_point_m = bounded_parameter("confirmation_low_body_point_m", .50, 0., 2.);
    evidence.short_box_m = bounded_parameter("confirmation_short_box_m", .95, 0., 2.);
    evidence.single_view_strong_max_depth_m = bounded_parameter(
      "single_view_strong_max_depth_m", 1000., .3, 1000.);
    evidence.single_view_max_projected_height_m = bounded_parameter(
      "single_view_max_projected_height_m", 1000., 1., 1000.);
    evidence.single_view_assessment = parse_single_view_assessment(
      declare_parameter("single_view_assessment", std::string("optical_depth")));
    evidence.angular_uncertainty = parse_angular_uncertainty(
      declare_parameter("angular_uncertainty", std::string("none")));
    auto & suppression = options.suppression;
    suppression.enabled = declare_parameter("secondary_suppression_enabled", false);
    suppression.neighborhood_m = bounded_parameter(
      "secondary_evaluation_radius_m", .80, gate, 5.0);
    const auto established = declare_parameter("secondary_established_support", 20);
    const auto nearby = declare_parameter("secondary_nearby_support", 15);
    const auto distinct = declare_parameter("secondary_distinct_frames", 2);
    const auto bearings = declare_parameter("secondary_independent_bearings", 2);
    if (established < 2 || nearby < 2 || distinct < 1 || bearings < 2) {
      throw std::invalid_argument("invalid secondary suppression evidence counts");
    }
    suppression.established_quality_support = static_cast<std::size_t>(established);
    suppression.nearby_quality_support = static_cast<std::size_t>(nearby);
    suppression.maximum_support_ratio = bounded_parameter(
      "secondary_max_support_ratio", .15, .01, .99);
    suppression.distinct_simultaneous_frames = static_cast<std::size_t>(distinct);
    suppression.independent_bearings = static_cast<std::size_t>(bearings);
    suppression.bearing_separation_rad = bounded_parameter(
      "secondary_bearing_separation_deg", 35., 1., 180.) * std::acos(-1.) / 180.;
    suppression.lateral_uncertainty_pixels = bounded_parameter(
      "secondary_lateral_uncertainty_pixels", 0., 0., 30.);
    suppression.maximum_neighborhood_m = bounded_parameter(
      "secondary_max_evaluation_radius_m", 1., gate, 5.);
    suppression.maximum_radial_offset_m = bounded_parameter(
      "secondary_max_radial_offset_m", .30, .01, gate);
    return TrackStore(gate, options);
  }

  // Align queued scans once their odometry transform is available.
  void process_scans()
  {
    while (localizer_ && !scans_.empty()) {
      const auto & scan = *scans_.front();
      const rclcpp::Time stamp(scan.header.stamp);
      geometry_msgs::msg::TransformStamped odom, laser, amcl;
      try {
        odom = tf_buffer_.lookupTransform("odom", "base_link", stamp);
        laser = tf_buffer_.lookupTransform("base_link", scan.header.frame_id, stamp);
        amcl = tf_buffer_.lookupTransform("map", "odom", tf2::TimePointZero);
      } catch (const tf2::TransformException &) {
        return;
      }
      std::vector<Point2> points;
      const auto mount = planar(laser.transform);
      for (std::size_t i = 0; i < scan.ranges.size(); i += 2) {
        const double range = scan.ranges[i];
        if (!std::isfinite(range) || range <= scan.range_min || range >= scan.range_max) {continue;}
        const double angle = scan.angle_min + i * static_cast<double>(scan.angle_increment);
        const auto point = compose(mount, {range * std::cos(angle), range * std::sin(angle), 0.0});
        points.push_back({point.x, point.y});
      }
      localizer_->update(
        stamp.nanoseconds(), planar(odom.transform), planar(amcl.transform), points);
      scans_.pop_front();
    }
  }

  // Map pose of the camera at acquisition: scan-refined map -> odom when it is
  // available, chained with the odometry transform at the image timestamp.
  // Returns nothing while a scan bracketing the image is still expected.
  std::optional<geometry_msgs::msg::TransformStamped> camera_transform(
    const std_msgs::msg::Header & header, SteadyClock::time_point received)
  {
    const rclcpp::Time stamp(header.stamp);
    if (localizer_) {
      if (localizer_->latest_stamp() < stamp.nanoseconds() &&
        SteadyClock::now() - received < 500ms)
      {
        return std::nullopt;
      }
      if (auto correction = localizer_->correction(stamp.nanoseconds(), 200000000)) {
        if (map_calibration_) {
          const auto base = planar(tf_buffer_.lookupTransform("odom", "base_link", stamp).transform);
          correction = compose(
            calibrate_pose(compose(*correction, base), *map_calibration_), inverse(base));
        }
        auto result = tf_buffer_.lookupTransform("odom", header.frame_id, stamp);
        tf2::Quaternion yaw;
        yaw.setRPY(0.0, 0.0, correction->yaw);
        tf2::Transform odom_camera;
        tf2::fromMsg(result.transform, odom_camera);
        result.transform = tf2::toMsg(
          tf2::Transform(yaw, tf2::Vector3(correction->x, correction->y, 0.0)) * odom_camera);
        result.header.frame_id = "map";
        ++refined_frames_;
        return result;
      }
    }
    return tf_buffer_.lookupTransform("map", header.frame_id, stamp);
  }

  // Reseed AMCL when stationary scan alignment shows it has drifted. Used only
  // for the return leg so the physical robot ends at its starting pose.
  bool correct_amcl()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!localizer_ || localizer_->score() < .6) {return false;}
    try {
      const auto odom = tf_buffer_.lookupTransform("odom", "base_link", tf2::TimePointZero);
      const auto base = tf_buffer_.lookupTransform("map", "base_link", tf2::TimePointZero);
      const auto correction = localizer_->correction(
        rclcpp::Time(odom.header.stamp).nanoseconds(), 500000000);
      if (!correction) {return false;}
      const auto refined = compose(*correction, planar(odom.transform));
      const auto error = compose(inverse(refined), planar(base.transform));
      if (std::hypot(error.x, error.y) < .15 && std::abs(error.yaw) < .05) {return false;}
      RCLCPP_INFO(get_logger(), "Correcting AMCL drift of %.3f m, %.3f rad",
        std::hypot(error.x, error.y), error.yaw);
      geometry_msgs::msg::PoseWithCovarianceStamped pose;
      pose.header.frame_id = "map";
      pose.header.stamp = odom.header.stamp;
      pose.pose.pose.position.x = refined.x;
      pose.pose.pose.position.y = refined.y;
      pose.pose.pose.orientation = yaw_quaternion(refined.yaw);
      pose.pose.covariance[0] = pose.pose.covariance[7] = .0025;
      pose.pose.covariance[35] = .0004;
      initial_pose_publisher_->publish(pose);
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  void process_pending()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    process_scans();
    const auto now = std::chrono::steady_clock::now();
    for (auto item = pending_.begin(); item != pending_.end();) {
      if (!item->depth) {
        item->depth = matching_depth(*item);
        if (item->depth) {
          if (item->depth->header.stamp == item->message->header.stamp) {
            ++exact_matches_;
          } else {
            ++tolerance_matches_;
          }
        }
      }
      const auto outcome = item->depth ?
        try_process(*item->message, *item->depth, item->received) : Processing::calibration;
      if (outcome == Processing::complete) {
        record_completion(item->message->header, true);
        processed_frames_.insert(stamp_ns(item->message->header.stamp));
        if (processed_frames_.size() > 128) {processed_frames_.erase(processed_frames_.begin());}
        item = pending_.erase(item);
      } else if (now - item->received > pending_timeout_) {
        if (!item->depth) {++depth_sync_failures_;}
        else if (outcome == Processing::transform) {++tf_failures_;}
        else {++input_failures_;}
        item = pending_.erase(item);
      } else {
        ++item;
      }
    }
  }

  void record_completion(const std_msgs::msg::Header & header, bool has_boxes)
  {
    if (!autonomous_) {return;}
    const auto stamp = stamp_ns(header.stamp);
    std::optional<double> yaw;
    if (scan_mode_ != "stationary") {
      try {
        const auto transform = tf_buffer_.lookupTransform(
          "map", header.frame_id, rclcpp::Time(header.stamp),
          rclcpp::Duration::from_seconds(0.0));
        tf2::Quaternion rotation;
        tf2::fromMsg(transform.transform.rotation, rotation);
        const auto forward = tf2::quatRotate(rotation, tf2::Vector3(0, 0, 1));
        yaw = std::atan2(forward.y(), forward.x());
      } catch (const tf2::TransformException &) {
        // Spatial coverage requires a transform at acquisition. The same
        // completion is still usable for timestamp-only stationary dwell.
      }
    }
    completed_frames_.try_emplace(stamp, CompletedFrame{yaw, has_boxes});
    while (completed_frames_.size() > 4096) {completed_frames_.erase(completed_frames_.begin());}
  }

  Processing try_process(
    const vision_msgs::msg::Detection2DArray & detections,
    const sensor_msgs::msg::Image & depth, SteadyClock::time_point received)
  {
    if (!camera_info_ || depth.width != camera_info_->width ||
      depth.height != camera_info_->height || depth.header.frame_id != detections.header.frame_id ||
      camera_info_->header.frame_id != detections.header.frame_id)
    {
      return Processing::calibration;
    }
    const CameraModel camera{
      camera_info_->k[0], camera_info_->k[4], camera_info_->k[2], camera_info_->k[5],
      camera_info_->width, camera_info_->height};
    if (!camera.valid()) {return Processing::calibration;}
    const auto decoded = decode_depth(depth);
    if (!decoded) {return Processing::calibration;}

    struct MeasuredBox
    {
      Observation observation;
      std::optional<Point3> optical;
      double u;
      double v;
    };
    const auto timestamp = stamp_ns(detections.header.stamp);
    std::vector<MeasuredBox> boxes;
    for (const auto & detection : detections.detections) {
      if (detection.header != detections.header) {continue;}
      std::optional<double> confidence;
      for (const auto & result : detection.results) {
        if (result.hypothesis.class_id == "person") {
          const auto score = result.hypothesis.score;
          const auto usable = std::isfinite(score) ? std::clamp(score, 0., 1.) : 0.;
          confidence = std::max(confidence.value_or(0.), usable);
        }
      }
      if (!confidence) {continue;}
      const BoundingBox box{
        detection.bbox.center.position.x, detection.bbox.center.position.y,
        detection.bbox.size_x, detection.bbox.size_y};
      const auto region = central_region(box, depth.width, depth.height, central_fraction_);
      if (!region) {continue;}
      const auto quality = measure_depth(
        *decoded, depth.width, depth.height, *region, min_depth_, max_depth_,
        min_valid_pixels_, min_valid_fraction_, foreground_depth_);
      const double u = 0.5 * (region->left + region->right - 1);
      const double v = 0.5 * (region->top + region->bottom - 1);
      const auto optical = quality.depth ? project_pixel(u, v, *quality.depth, camera) : std::nullopt;
      boxes.push_back({{{}, timestamp, *confidence, box, quality, {}}, optical, u, v});
    }
    std::vector<Observation> observations;
    std::size_t projected = 0;
    try {
      std::optional<geometry_msgs::msg::TransformStamped> transform;
      std::optional<tf2::Matrix3x3> rotation;
      if (std::any_of(boxes.begin(), boxes.end(),
        [](const auto & box) {return box.optical.has_value();}))
      {
        transform = camera_transform(detections.header, received);
        if (!transform) {return Processing::transform;}
        if (tracks_.uses_measurement_uncertainty() || merge_log_.is_open()) {
          tf2::Quaternion quaternion;
          tf2::fromMsg(transform->transform.rotation, quaternion);
          rotation.emplace(quaternion);
        }
      }
      for (auto & box : boxes) {
        const auto & quality = box.observation.depth;
        if (observation_log_.is_open()) {
          observation_log_ << "depth " << timestamp << ' ' << box.observation.confidence <<
            ' ' << box.observation.box.center_x << ' ' << box.observation.box.center_y <<
            ' ' << quality.valid << ' ' << quality.total << ' ' << quality.median <<
            ' ' << quality.mad << ' ' << quality.selected_pixels << ' ' << quality.selected_mad <<
            ' ' << quality.depth.value_or(0.) << ' ' << stamp_ns(depth.header.stamp) <<
            ' ' << box.observation.box.width << ' ' << box.observation.box.height << '\n';
        }
        if (!box.optical) {continue;}
        ++projected;
        geometry_msgs::msg::PointStamped source;
        source.header = detections.header;
        source.point.x = box.optical->x;
        source.point.y = box.optical->y;
        source.point.z = box.optical->z;
        geometry_msgs::msg::PointStamped map_point;
        tf2::doTransform(source, map_point, *transform);
        const Point3 observation{map_point.point.x, map_point.point.y, map_point.point.z};
        if (!valid_person_point(observation, max_person_height_)) {
          ++geometry_rejections_;
          continue;
        }
        const auto & camera_position = transform->transform.translation;
        box.observation.position = observation;
        box.observation.camera_position = {camera_position.x, camera_position.y, camera_position.z};
        box.observation.projected_width = box.observation.box.width * box.optical->z / camera.fx;
        box.observation.projected_height = box.observation.box.height * box.optical->z / camera.fy;
        if (rotation) {
          const auto & x = (*rotation)[0];
          const auto & y = (*rotation)[1];
          box.observation.projection = horizontal_projection(camera, box.u, box.v, box.optical->z,
            {x.x(), x.y(), x.z()}, {y.x(), y.y(), y.z()});
        }
        observations.push_back(box.observation);
        if (observation_log_.is_open()) {write_observation(observation_log_, box.observation);}
      }
    } catch (const tf2::TransformException &) {
      return Processing::transform;
    }
    if (observation_log_.is_open()) {
      observation_log_.flush();
      if (!observation_log_) {
        RCLCPP_ERROR(get_logger(), "Observation log write failed");
        observation_log_.close();
      }
    }
    localized_boxes_ += observations.size();
    rejected_boxes_ += detections.detections.size() - projected;
    if (!observations.empty()) {
      tracks_.add_frame(timestamp, observations);
      publish_markers(timestamp);
    }
    return Processing::complete;
  }

  void publish_markers(std::optional<std::int64_t> acquisition_stamp = std::nullopt)
  {
    visualization_msgs::msg::MarkerArray output;
    for (const auto id : tracks_.retired_ids()) {
      const auto markers = track_delete_markers(id, now());
      output.markers.insert(output.markers.end(), markers.begin(), markers.end());
    }
    const auto classifications = tracks_.classify_all();
    for (std::size_t index = 0; index < tracks_.all().size(); ++index) {
      const auto & track = tracks_.all()[index];
      const auto & assessment = classifications[index];
      const bool confirmed = assessment.classification == TrackClassification::confirmed;
      const bool suppressed = assessment.classification == TrackClassification::suppressed;
      const auto prior = published_states_.find(track.id);
      if (merge_log_.is_open() && confirmed &&
        (prior == published_states_.end() || prior->second != TrackClassification::confirmed))
      {
        tracks_.write_confirmation_diagnostics(
          merge_log_, track, acquisition_stamp.value_or(now().nanoseconds()));
        merge_log_.flush();
      }
      if (merge_log_.is_open() && prior != published_states_.end() &&
        prior->second != assessment.classification &&
        (prior->second == TrackClassification::suppressed || suppressed))
      {
        const auto name = [](TrackClassification state) {
            return state == TrackClassification::confirmed ? "confirmed" :
                   (state == TrackClassification::suppressed ? "suppressed" : "tentative");
          };
        merge_log_ << "classification_transition " << now().nanoseconds() << ' ' << track.id <<
          " from=" << name(prior->second) << " to=" << name(assessment.classification) <<
          " reason=" << assessment.reason << " quality_support=" << assessment.quality_support <<
          " independent_bearings=" << assessment.independent_bearings;
        if (assessment.influenced_by) {
          merge_log_ << " influenced_by=" << *assessment.influenced_by <<
            " distance_m=" << assessment.neighbor_distance <<
            " evaluation_radius_m=" << assessment.evaluation_radius <<
            " neighbor_quality_support=" << assessment.neighbor_quality_support <<
            " support_ratio=" << assessment.support_ratio <<
            " simultaneous_frames=" << assessment.simultaneous_frames;
        }
        merge_log_ << '\n';
        merge_log_.flush();
      }
      published_states_[track.id] = assessment.classification;
      visualization_msgs::msg::Marker sphere;
      sphere.header.frame_id = "map";
      sphere.header.stamp = now();
      sphere.ns = "people";
      sphere.id = static_cast<int>(track.id * 2);
      sphere.type = visualization_msgs::msg::Marker::SPHERE;
      sphere.action = visualization_msgs::msg::Marker::ADD;
      sphere.pose.position.x = track.mean.x;
      sphere.pose.position.y = track.mean.y;
      sphere.pose.position.z = track.mean.z;
      sphere.pose.orientation.w = 1.0;
      sphere.scale.x = sphere.scale.y = sphere.scale.z = confirmed ? 0.45 : 0.25;
      sphere.color.r = confirmed ? 0.15F : (suppressed ? 0.75F : 1.0F);
      sphere.color.g = confirmed ? 0.9F : (suppressed ? 0.2F : 0.75F);
      sphere.color.b = suppressed ? 0.8F : 0.1F;
      sphere.color.a = confirmed ? 0.95F : 0.55F;
      output.markers.push_back(sphere);

      visualization_msgs::msg::Marker text = sphere;
      text.ns = "people_labels";
      text.id = static_cast<int>(track.id * 2 + 1);
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.pose.position.y += 0.45;
      text.pose.position.z += 0.40;
      text.scale.z = 0.42;
      text.color.r = 0.05F;
      text.color.g = 0.11F;
      text.color.b = 0.24F;
      text.color.a = 1.0F;
      text.text = (confirmed ? "person " : (suppressed ? "suppressed " : "tentative ")) +
        std::to_string(track.id) +
        " (n=" + std::to_string(track.observations) + ")";
      output.markers.push_back(text);
    }
    marker_publisher_->publish(output);
  }

  std::optional<geometry_msgs::msg::Pose> current_pose()
  {
    try {
      const auto transform = tf_buffer_.lookupTransform("map", "base_link", tf2::TimePointZero);
      geometry_msgs::msg::Pose pose;
      pose.position.x = transform.transform.translation.x;
      pose.position.y = transform.transform.translation.y;
      pose.position.z = transform.transform.translation.z;
      pose.orientation = transform.transform.rotation;
      return pose;
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  bool running() const
  {
    return rclcpp::ok() && !stopping_.load();
  }

  bool active(const rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr & client)
  {
    if (!client->service_is_ready()) {return false;}
    auto response = client->async_send_request(
      std::make_shared<lifecycle_msgs::srv::GetState::Request>());
    if (response.wait_for(500ms) != std::future_status::ready) {
      client->remove_pending_request(response);
      return false;
    }
    return response.get()->current_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  }

  bool wait_for_task(Navigator & navigator, std::chrono::seconds timeout)
  {
    const auto deadline = SteadyClock::now() + timeout;
    while (running() && SteadyClock::now() < deadline) {
      if (navigator.IsTaskComplete()) {
        return navigator.GetResult() == rclcpp_action::ResultCode::SUCCEEDED;
      }
      std::this_thread::sleep_for(25ms);
    }
    RCLCPP_WARN(get_logger(), "Canceling active goal after timeout or shutdown");
    navigator.CancelTask();
    return false;
  }

  struct Timing
  {
    double sim{};
    double wall{};
    unsigned calls{};
  };

  template<typename Operation>
  auto timed(Timing & total, Operation operation, const char * phase = nullptr)
  {
    const auto sim = now();
    const auto wall = SteadyClock::now();
    const auto result = operation();
    const auto end = now();
    total.sim += (end - sim).seconds();
    total.wall += std::chrono::duration<double>(SteadyClock::now() - wall).count();
    ++total.calls;
    if (phase && log_phases_) {
      std::lock_guard<std::mutex> lock(mutex_);
      merge_log_ << "acquisition_phase " << sim.nanoseconds() << ' ' << end.nanoseconds() <<
        ' ' << phase << '\n';
    }
    return result;
  }

  template<typename Start>
  bool run_action(Navigator & navigator, const char * label, std::chrono::seconds timeout,
    Timing & motion, Start start)
  {
    for (int attempt = 0; attempt <= navigation_retries_ && running(); ++attempt) {
      const bool accepted = timed(action_dispatch_, start);
      if (accepted && timed(motion, [&]() {return wait_for_task(navigator, timeout);}, label))
      {
        return true;
      }
      ++failed_actions_;
      if (accepted) {
        RCLCPP_WARN(get_logger(), "%s attempt %d failed with result %d",
          label, attempt + 1, static_cast<int>(navigator.GetResult()));
      } else {
        RCLCPP_WARN(get_logger(), "%s attempt %d did not get goal acceptance", label, attempt + 1);
      }
    }
    return false;
  }

  bool navigate_to(Navigator & navigator, const geometry_msgs::msg::Pose & pose, Timing & motion)
  {
    const auto goal = std::make_shared<geometry_msgs::msg::Pose>(pose);
    return run_action(navigator, "NavigateToPose", 180s, motion, [&]() {
      return navigate_probe_->action_server_is_ready() && navigator.GoToPose(goal);
    });
  }

  bool face_heading(Navigator & navigator, double heading)
  {
    if (!spin_probe_->action_server_is_ready()) {return false;}
    if (const auto pose = current_pose()) {
      constexpr double two_pi = 6.283185307179586;
      const double delta = std::remainder(heading - yaw_of(pose->orientation), two_pi);
      if (std::abs(delta) <= 0.06) {return true;}
    }
    return run_action(navigator, "Spin", 45s, rotation_, [&]() {
      const auto pose = current_pose();
      if (!pose || !spin_probe_->action_server_is_ready()) {return false;}
      return navigator.Spin(std::remainder(heading - yaw_of(pose->orientation), 6.283185307179586));
    });
  }

  bool wait_until(const rclcpp::Time & target, SteadyClock::time_point deadline)
  {
    while (running() && SteadyClock::now() < deadline && now() < target) {
      std::this_thread::sleep_for(25ms);
    }
    return running() && now() >= target;
  }

  bool observe()
  {
    const auto first = now() + rclcpp::Duration::from_seconds(settling_seconds_);
    const auto deadline = SteadyClock::now() + 45s;
    if (!timed(settling_, [&]() {return wait_until(first, deadline);}, "settle")) {return false;}
    return timed(observation_, [&]() {
      const auto target = first + rclcpp::Duration::from_seconds(dwell_seconds_);
      const auto last = first + rclcpp::Duration::from_seconds(
        fresh_required_ ? maximum_dwell_ : dwell_seconds_);
      if (!fresh_required_) {wait_until(target, deadline);}
      while (running()) {
        const auto time = now();
        std::size_t count;
        std::int64_t span;
        double minimum = minimum_dwell_;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          const auto cutoff = std::min(time.nanoseconds(), last.nanoseconds());
          count = fresh_frames(completed_frames_, first.nanoseconds(), cutoff);
          span = minimum_frame_span_ns_ > 0 ?
            fresh_frame_span(completed_frames_, first.nanoseconds(), cutoff) : 0;
          if (person_dwell_ > minimum && saw_boxes(completed_frames_, first.nanoseconds(), cutoff)) {
            minimum = person_dwell_;
          }
        }
        const auto result = fresh_required_ ?
          observation_decision((time - first).seconds(), minimum, maximum_dwell_,
            span >= minimum_frame_span_ns_ ? count : 0, fresh_required_) :
          (time >= target ? ObservationDecision::complete : ObservationDecision::waiting);
        if (result != ObservationDecision::waiting || SteadyClock::now() >= deadline) {
          stationary_frames_ += count;
          if (result == ObservationDecision::complete) {return true;}
          ++observation_timeouts_;
          RCLCPP_WARN(get_logger(),
            "Observation deadline: %zu/%zu fresh completed frames spanning %.3f s",
            count, fresh_required_, static_cast<double>(span) / 1e9);
          return false;
        }
        std::this_thread::sleep_for(25ms);
      }
      return false;
    }, "observe");
  }

  std::vector<bool> observe_sweep(Navigator & navigator, const std::vector<double> & headings)
  {
    std::vector<bool> observed(headings.size());
    const auto pose = current_pose();
    if (!pose || headings.size() < 2) {return observed;}
    const auto arc = scan_arc(yaw_of(pose->orientation), headings, scan_mode_ == "full");
    if (std::abs(arc) < .3) {return observed;}
    const auto start = now();
    ++sweeps_;
    // A relative yaw cannot be retried verbatim after partial progress.
    // Recheck observed sectors and fall back to absolute stationary headings.
    const bool accepted = timed(action_dispatch_, [&]() {
      return spin_probe_->action_server_is_ready() && navigator.Spin(arc);
    });
    if (!accepted || !timed(rotation_, [&]() {return wait_for_task(navigator, 45s);})) {
      ++failed_actions_;
      return observed;
    }
    const auto end = now() + rclcpp::Duration::from_seconds(sweep_drain_);
    timed(observation_, [&]() {return wait_until(end, SteadyClock::now() + 5s);});
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < headings.size(); ++i) {
      observed[i] = sector_observed(completed_frames_, start.nanoseconds(),
        std::min(end.nanoseconds(), now().nanoseconds()), headings[i], std::max<std::size_t>(fresh_required_, 2));
      sweep_sectors_ += observed[i];
    }
    return observed;
  }

  void log_timing(const char * phase, const Timing & timing)
  {
    RCLCPP_INFO(get_logger(), "Timing %s: sim=%.3f s wall=%.3f s calls=%u",
      phase, timing.sim, timing.wall, timing.calls);
  }

  void log_perception()
  {
    if (merge_log_.is_open()) {
      tracks_.write_merge_diagnostics(merge_log_, now().nanoseconds());
      merge_log_.flush();
    }
    const auto classifications = tracks_.classify_all();
    const auto confirmed = static_cast<std::size_t>(std::count_if(
      classifications.begin(), classifications.end(), [](const auto & assessment) {
        return assessment.classification == TrackClassification::confirmed;
      }));
    const auto suppressed = static_cast<std::size_t>(std::count_if(
      classifications.begin(), classifications.end(), [](const auto & assessment) {
        return assessment.classification == TrackClassification::suppressed;
      }));
    RCLCPP_INFO(get_logger(),
      "Perception: arrays=%zu nonempty=%zu exact_depth=%zu near_depth=%zu localized=%zu "
      "depth_fail=%zu tf_fail=%zu input_fail=%zu rejected_boxes=%zu geometry_rejects=%zu queue_drops=%zu "
      "confirmed=%zu tentative=%zu suppressed=%zu pending=%zu consolidated=%zu",
      detection_arrays_, nonempty_arrays_, exact_matches_, tolerance_matches_, localized_boxes_,
      depth_sync_failures_, tf_failures_, input_failures_, rejected_boxes_, geometry_rejections_, queue_drops_,
      confirmed, tracks_.all().size() - confirmed - suppressed, suppressed, pending_.size(),
      tracks_.retired_ids().size());
    if (localizer_) {
      RCLCPP_INFO(get_logger(), "Scan pose refinement: frames=%zu score=%.3f recoveries=%zu",
        refined_frames_, localizer_->score(), localizer_->recoveries());
    }
  }

  void run_navigation()
  {
    std::optional<geometry_msgs::msg::Pose> start;
    const auto readiness_deadline = SteadyClock::now() + 60s;
    RCLCPP_INFO(get_logger(), "Waiting for active Nav2, localization and action servers");
    while (running() && SteadyClock::now() < readiness_deadline) {
      if (now().nanoseconds() > 0 && navigate_probe_->action_server_is_ready() &&
        spin_probe_->action_server_is_ready() && active(amcl_state_) && active(navigator_state_) &&
        (start = current_pose()))
      {
        break;
      }
      std::this_thread::sleep_for(250ms);
    }
    if (!start || !running()) {
      RCLCPP_WARN(get_logger(), "Navigation ended before dispatch: Nav2/localization unavailable or stopped");
      return;
    }

    // MRTP spins this Node itself. Its readiness helper would republish /initialpose.
    Navigator navigator;
    navigator.set_parameter(rclcpp::Parameter(
      "use_sim_time", get_parameter("use_sim_time").as_bool()));
    rclcpp::spin_some(navigator.get_node_base_interface());
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (map_subscription_ && !map_bounds_received_) {
        RCLCPP_WARN(get_logger(), "Waiting for map metadata; bounds validation starts on receipt");
      }
    }
    const auto * route = &kWaypoints;
    if (route_plan_ == "time65") {route = &kRuntimeWaypoints;}
    if (route_plan_ == "demo_optimized") {route = &kDemoWaypoints;}
    const auto count = waypoint_limit_ < 0 ? route->size() :
      std::min(route->size(), static_cast<std::size_t>(waypoint_limit_));
    RCLCPP_INFO(get_logger(), "Saved runtime start (%.3f, %.3f, yaw %.3f), visiting %zu waypoints",
      start->position.x, start->position.y, yaw_of(start->orientation), count);
    const auto wall_start = SteadyClock::now();
    const auto sim_start = now();

    std::size_t visited = 0, failed = 0, completed_headings = 0;
    for (std::size_t index = 0; index < count && running(); ++index) {
      const auto & waypoint = (*route)[index];
      geometry_msgs::msg::Pose goal;
      goal.position.x = waypoint.x;
      goal.position.y = waypoint.y;
      goal.orientation = yaw_quaternion(waypoint.headings.front());
      RCLCPP_INFO(get_logger(), "Waypoint %zu/%zu (%.3f, %.3f), %zu headings",
        index + 1, count, waypoint.x, waypoint.y, waypoint.headings.size());
      if (!navigate_to(navigator, goal, translation_)) {
        ++failed;
        RCLCPP_WARN(get_logger(), "Waypoint %zu failed to reach", index + 1);
        continue;
      }
      ++visited;
      std::size_t observed = 0;
      const auto swept = scan_mode_ == "stationary" ? std::vector<bool>(waypoint.headings.size()) :
        observe_sweep(navigator, waypoint.headings);
      for (std::size_t i = 0; i < waypoint.headings.size(); ++i) {
        if (!running()) {break;}
        const auto heading = waypoint.headings[i];
        if (!swept[i] && (!face_heading(navigator, heading) || !observe())) {
          RCLCPP_WARN(get_logger(), "Waypoint %zu failed to observe heading %.3f", index + 1, heading);
          if (!running()) {break;}
          continue;
        }
        ++observed;
        ++completed_headings;
      }
      if (observed != waypoint.headings.size()) {++failed;}
      RCLCPP_INFO(get_logger(), "Waypoint %zu visited, observed %zu/%zu headings",
        index + 1, observed, waypoint.headings.size());
    }

    bool returned = false;
    if (running() && count > 0) {
      RCLCPP_INFO(get_logger(), "Returning to the saved start pose");
      const auto relocalize = [this]() {
          std::this_thread::sleep_for(500ms);
          if (!correct_amcl()) {return false;}
          std::this_thread::sleep_for(1500ms);
          return true;
        };
      relocalize();
      returned = navigate_to(navigator, *start, return_motion_);
      // Drift found on arrival means the robot stopped beside its start.
      for (int attempt = 0; attempt < 2 && returned && running() && relocalize(); ++attempt) {
        returned = navigate_to(navigator, *start, return_motion_);
      }
      if (returned) {
        if (const auto pose = current_pose()) {
          RCLCPP_INFO(get_logger(), "Return offset from start: %.3f m",
            std::hypot(pose->position.x - start->position.x, pose->position.y - start->position.y));
        }
      }
      // Let the last in-flight detector predictions reach perception before summarizing.
      timed(drain_, [&]() {
        const auto deadline = SteadyClock::now() + 1500ms;
        while (running() && SteadyClock::now() < deadline) {std::this_thread::sleep_for(50ms);}
        return true;
      });
    }
    RCLCPP_INFO(get_logger(),
      "Search %s: visited=%zu planned=%zu incomplete=%zu headings=%zu action_failures=%zu "
      "return=%s sim=%.2f s wall=%.2f s",
      running() ? "finished" : "interrupted", visited, count, failed, completed_headings,
      failed_actions_, returned ? "succeeded" : "not achieved", (now() - sim_start).seconds(),
      std::chrono::duration<double>(SteadyClock::now() - wall_start).count());
    log_timing("navigate", translation_);
    log_timing("rotate", rotation_);
    log_timing("settle", settling_);
    log_timing("observe", observation_);
    log_timing("action_dispatch", action_dispatch_);
    log_timing("return", return_motion_);
    log_timing("final_drain", drain_);
    RCLCPP_INFO(get_logger(), "Scan evidence: sweeps=%zu swept_sectors=%zu stationary_frames=%zu timeouts=%zu",
      sweeps_, sweep_sectors_, stationary_frames_, observation_timeouts_);
    std::lock_guard<std::mutex> lock(mutex_);
    finished_ = true;
    if (!pending_.empty()) {
      queue_drops_ += pending_.size();
      pending_.clear();
    }
    tracks_.consolidate();
    log_perception();
    for (const auto & track : tracks_.all()) {
      if (!tracks_.is_confirmed(track)) {continue;}
      RCLCPP_INFO(get_logger(), "Confirmed person %zu: (%.3f, %.3f, %.3f), observations=%zu",
        track.id, track.mean.x, track.mean.y, track.mean.z, track.observations);
    }
    publish_markers();
  }

  bool autonomous_{};
  std::int64_t depth_tolerance_ns_{};
  std::int64_t depth_buffer_ns_{};
  std::chrono::duration<double> pending_timeout_{};
  double central_fraction_{};
  std::size_t min_valid_pixels_{};
  double min_valid_fraction_{};
  double min_depth_{};
  double max_depth_{};
  bool foreground_depth_{};
  double max_person_height_{};
  double dwell_seconds_{};
  double settling_seconds_{};
  double minimum_dwell_{}, maximum_dwell_{}, person_dwell_{}, sweep_drain_{};
  std::size_t fresh_required_{};
  std::int64_t minimum_frame_span_ns_{};
  std::string scan_mode_, route_plan_;
  Timing translation_, rotation_, settling_, observation_, action_dispatch_, return_motion_, drain_;
  std::size_t stationary_frames_{}, observation_timeouts_{}, sweeps_{}, sweep_sectors_{};
  int waypoint_limit_{};
  int navigation_retries_{};

  mutable std::mutex mutex_;
  std::map<std::int64_t, sensor_msgs::msg::Image::ConstSharedPtr> depth_buffer_;
  std::set<std::int64_t> processed_frames_;
  CompletedFrames completed_frames_;
  std::deque<PendingDetection> pending_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info_;
  TrackStore tracks_;
  std::string refine_pose_;
  std::optional<MapCalibration> map_calibration_;
  std::optional<ScanLocalizer> localizer_;
  std::deque<sensor_msgs::msg::LaserScan::ConstSharedPtr> scans_;
  std::size_t refined_frames_{};
  std::ofstream observation_log_;
  std::ofstream merge_log_;
  bool log_phases_{};
  std::map<std::size_t, TrackClassification> published_states_;
  bool finished_{};
  bool map_bounds_received_{};
  std::size_t detection_arrays_{};
  std::size_t nonempty_arrays_{};
  std::size_t exact_matches_{};
  std::size_t tolerance_matches_{};
  std::size_t localized_boxes_{};
  std::size_t rejected_boxes_{};
  std::size_t geometry_rejections_{};
  std::size_t queue_drops_{};
  std::size_t depth_sync_failures_{};
  std::size_t tf_failures_{};
  std::size_t input_failures_{};
  std::size_t failed_actions_{};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detection_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_subscription_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr occupancy_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
  rclcpp::TimerBase::SharedPtr processing_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr amcl_state_, navigator_state_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr navigate_probe_;
  rclcpp_action::Client<nav2_msgs::action::Spin>::SharedPtr spin_probe_;
  std::atomic<bool> stopping_{false};
  std::thread navigation_thread_;
};

}  // namespace warehouse_search

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, warehouse_search::stop_on_signal);
  std::signal(SIGTERM, warehouse_search::stop_on_signal);
  auto node = std::make_shared<warehouse_search::SearchNode>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  node->start_navigation();
  while (rclcpp::ok() && !warehouse_search::shutdown_requested) {
    executor.spin_once(std::chrono::milliseconds(100));
  }
  node->stop_navigation();
  rclcpp::shutdown();
  return 0;
}
