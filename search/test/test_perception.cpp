#include "search/perception.hpp"
#include "search/scan_timing.hpp"
#include "search/track_markers.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <vector>

using warehouse_search::BoundingBox;
using warehouse_search::CameraModel;
using warehouse_search::Point3;
using warehouse_search::Observation;
using warehouse_search::TrackStore;

namespace
{
Observation detection(double x, double z = 1, double pixel = 0, double confidence = 0)
{
  Observation result;
  result.position = {x, 0, z};
  result.confidence = confidence;
  result.box = {pixel, 30, 10, 20};
  return result;
}

Observation supported_detection(
  double x, double camera_x = -4., double camera_y = 0., double pixel = 20.,
  double confidence = .9)
{
  auto result = detection(x, .85, pixel, confidence);
  result.camera_position = {camera_x, camera_y, .25};
  result.projected_width = .45;
  result.projected_height = 1.5;
  result.depth = {400, 400, 4., .04, 320, .03, 4.};
  return result;
}

warehouse_search::TrackingOptions suppression_options()
{
  warehouse_search::TrackingOptions options{5, false, warehouse_search::Weighting::uniform, 2};
  options.confirmation.enabled = true;
  options.confirmation.single_view_strong_max_depth_m = 8.;
  options.separation_frames = 2;
  options.suppression.enabled = true;
  return options;
}

warehouse_search::TrackingOptions adaptive_suppression_options()
{
  auto options = suppression_options();
  options.suppression.neighborhood_m = .60;
  options.suppression.lateral_uncertainty_pixels = 5.;
  options.suppression.maximum_support_ratio = .18;
  return options;
}

void add_established_person(TrackStore & tracker)
{
  for (std::int64_t stamp = 1; stamp <= 105; ++stamp) {
    const auto view = stamp % 2 == 0 ? supported_detection(0., 0., -4.) :
      supported_detection(0., -4., 0.);
    tracker.add_frame(stamp, {view});
  }
}
}  // namespace

TEST(BoundingBox, ClipsCentralRegionToImage)
{
  const auto region = warehouse_search::central_region(BoundingBox{1, 2, 10, 8}, 8, 6, 1.0);
  ASSERT_TRUE(region);
  EXPECT_EQ(region->left, 0);
  EXPECT_EQ(region->top, 0);
  EXPECT_EQ(region->right, 6);
  EXPECT_EQ(region->bottom, 6);
}

TEST(Depth, FiltersInvalidValuesAndComputesMedian)
{
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<float> depth{inf, -1, 2, 1000, 4, 3, 0, std::nanf(""), 8};
  const auto result = warehouse_search::median_depth(
    depth, 3, 3, {0, 0, 3, 3}, 0.3, 100.0, 3, 0.3);
  ASSERT_TRUE(result);
  EXPECT_DOUBLE_EQ(*result, 3.5);
}

TEST(Projection, UsesPinholeCalibration)
{
  const auto point = warehouse_search::project_pixel(
    420, 140, 2, CameraModel{400, 400, 320, 240, 640, 480});
  ASSERT_TRUE(point);
  EXPECT_DOUBLE_EQ(point->x, 0.5);
  EXPECT_DOUBLE_EQ(point->y, -0.5);
  EXPECT_DOUBLE_EQ(point->z, 2.0);
}

TEST(Projection, PropagatesPixelAndDepthVarianceThroughMapRotation)
{
  const CameraModel camera{100., 100., 100., 100., 320, 240};
  auto observation = supported_detection(5.);
  observation.camera_position = {0., 0., 0.};
  observation.box = {120., 110., 12., 30.};
  observation.depth = {400, 400, 5.3, .1, 320, .03, 5.};
  observation.projection = warehouse_search::horizontal_projection(
    camera, 120., 110., 5., {0., 0., 1.}, {-.6, .8, 0.});
  ASSERT_TRUE(observation.projection);
  EXPECT_NEAR(observation.projection->x[2], 1., 1e-12);
  EXPECT_NEAR(observation.projection->y[0], -.03, 1e-12);
  EXPECT_NEAR(observation.projection->y[1], .04, 1e-12);
  EXPECT_NEAR(observation.projection->y[2], -.04, 1e-12);

  const auto covariance = warehouse_search::measurement_covariance(observation);
  const double depth_variance = .02 * .02 + std::pow(1.4826 * .03, 2) + .8 * .2 * .3 * .3;
  EXPECT_NEAR(covariance.xx, depth_variance + .26 * .26 + .01 * .01, 1e-12);
  EXPECT_NEAR(covariance.xy, -.04 * depth_variance, 1e-12);
  EXPECT_NEAR(covariance.yy, 64. * (.03 * .03 + .04 * .04) +
    .04 * .04 * depth_variance + .01 * .01, 1e-12);
  observation.confidence = .1;
  EXPECT_DOUBLE_EQ(warehouse_search::measurement_covariance(observation).yy, covariance.yy);
  observation.box.center_y = 15.;
  EXPECT_GT(warehouse_search::measurement_covariance(observation).yy, covariance.yy);

  std::stringstream log;
  warehouse_search::write_observation(log, observation);
  std::string record;
  log >> record;
  Observation parsed;
  ASSERT_TRUE(warehouse_search::read_observation(log, parsed));
  ASSERT_TRUE(parsed.projection);
  EXPECT_EQ(parsed.projection->image_width, 320U);
  EXPECT_EQ(parsed.projection->image_height, 240U);
  EXPECT_NEAR(parsed.projection->y[2], observation.projection->y[2], 1e-12);
}

TEST(Estimation, StaticKalmanMatchesIndependentGaussianFusion)
{
  warehouse_search::TrackingOptions options;
  options.estimation = warehouse_search::Estimation::kalman;
  TrackStore tracks(.6, options);
  tracks.add_frame(1, {supported_detection(0.)});
  tracks.add_frame(2, {supported_detection(.4)});
  ASSERT_EQ(tracks.all().size(), 1U);
  const auto & track = tracks.all().front();
  ASSERT_TRUE(track.covariance);
  EXPECT_NEAR(track.mean.x, .2, 1e-12);
  EXPECT_NEAR(track.covariance->xx, .125, 1e-12);
  EXPECT_NEAR(track.covariance->yy, .125, 1e-12);
  EXPECT_DOUBLE_EQ(track.covariance->xy, 0.);
  EXPECT_EQ(track.observations, 2U);
}

TEST(Estimation, JosephUpdateStaysPositiveDefiniteWithUnequalAxes)
{
  auto observation = supported_detection(9., -4., -13.);
  const CameraModel camera{200., 200., 160., 120., 320, 240};
  const double angle = std::sqrt(.5);
  observation.projection = warehouse_search::horizontal_projection(camera, 160., 120., 12.,
    {angle, 0., angle}, {-angle, 0., angle});
  warehouse_search::Track track;
  for (int index = 0; index < 10000; ++index) {
    warehouse_search::update_position(track, observation, warehouse_search::Estimation::kalman);
  }
  ASSERT_TRUE(track.covariance);
  const auto covariance = *track.covariance;
  EXPECT_NEAR(track.mean.x, 9., 1e-12);
  EXPECT_GT(covariance.xx, 0.);
  EXPECT_GT(covariance.yy, 0.);
  EXPECT_GT(covariance.xx * covariance.yy - covariance.xy * covariance.xy, 0.);
}

TEST(Estimation, SameBearingBurstContributesOneViewAndKeepsDetectionCounts)
{
  warehouse_search::TrackingOptions options;
  options.estimation = warehouse_search::Estimation::viewpoint_kalman;
  TrackStore tracks(.6, options);
  for (std::int64_t stamp = 1; stamp <= 100; ++stamp) {
    tracks.add_frame(stamp, {supported_detection(0., -4. - stamp / 100.)});
  }
  ASSERT_EQ(tracks.all().size(), 1U);
  ASSERT_TRUE(tracks.all().front().covariance);
  EXPECT_NEAR(tracks.all().front().covariance->xx, .25, 1e-12);
  tracks.add_frame(101, {supported_detection(.4, 4.)});
  const auto & track = tracks.all().front();
  ASSERT_TRUE(track.covariance);
  EXPECT_EQ(track.observations, 101U);
  EXPECT_EQ(track.viewpoints.size(), 2U);
  EXPECT_NEAR(track.mean.x, .2, 1e-12);
  EXPECT_NEAR(track.covariance->xx, .125, 1e-12);
}

TEST(Estimation, PreservesGateAndCoDetectedPeopleWithUnequalSupport)
{
  for (auto estimation : {warehouse_search::Estimation::kalman,
    warehouse_search::Estimation::viewpoint_kalman})
  {
    for (const double separation : {.35, .6, .601, 1.2}) {
      warehouse_search::TrackingOptions options;
      options.estimation = estimation;
      options.separation_frames = 2;
      TrackStore tracks(.6, options);
      const auto first = supported_detection(0., -4., 0., 20.);
      const auto second = supported_detection(separation, -4., 0., 60.);
      tracks.add_frame(1, {first, second});
      EXPECT_FALSE(tracks.is_confirmed(tracks.all().front()));
      tracks.add_frame(2, {first, second});
      for (std::int64_t stamp = 3; stamp <= 20; ++stamp) {tracks.add_frame(stamp, {first});}
      ASSERT_EQ(tracks.all().size(), 2U);
      EXPECT_TRUE(tracks.is_confirmed(tracks.all()[0]));
      EXPECT_TRUE(tracks.is_confirmed(tracks.all()[1]));
      EXPECT_EQ(tracks.all()[0].observations, 20U);
      EXPECT_EQ(tracks.all()[1].observations, 2U);
      EXPECT_NEAR(tracks.all()[1].mean.x, separation, 1e-12);
    }
  }
}

TEST(Timestamps, ExactPreferredAndToleranceEnforced)
{
  const std::vector<std::int64_t> stamps{900, 1000, 1100};
  ASSERT_TRUE(warehouse_search::closest_timestamp(stamps, 1000, 0));
  EXPECT_EQ(*warehouse_search::closest_timestamp(stamps, 1000, 0), 1U);
  EXPECT_EQ(*warehouse_search::closest_timestamp(stamps, 1040, 50), 1U);
  EXPECT_FALSE(warehouse_search::closest_timestamp(stamps, 1040, 30));
}

TEST(Calibration, MissingCalibrationRejectsProjection)
{
  EXPECT_FALSE(warehouse_search::project_pixel(1, 1, 1, CameraModel{}));
}

TEST(Localization, FiltersPointsOutsideStandingHeight)
{
  EXPECT_TRUE(warehouse_search::valid_person_point({0.9, -0.9, 0.88}, 2.3));
  EXPECT_FALSE(warehouse_search::valid_person_point({-7.3, -0.3, 2.466}, 2.3));
  EXPECT_FALSE(warehouse_search::valid_person_point({1.0, 1.0, -0.1}, 2.3));
  EXPECT_FALSE(warehouse_search::valid_person_point(
    {std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0}, 2.3));
}

TEST(Tracking, RunningAverageAndDuplicateAssociation)
{
  TrackStore tracks;
  tracks.add_frame(1, {detection(0)});
  tracks.add_frame(2, {detection(.4, 3)});
  ASSERT_EQ(tracks.all().size(), 1U);
  EXPECT_DOUBLE_EQ(tracks.all()[0].mean.x, 0.2);
  EXPECT_DOUBLE_EQ(tracks.all()[0].mean.z, 2.0);
  EXPECT_EQ(tracks.all()[0].observations, 2U);
}

TEST(Tracking, CreatesDistinctTrackOutsideMergeRadius)
{
  TrackStore tracks;
  tracks.add_frame(1, {detection(0)});
  tracks.add_frame(2, {detection(.61)});
  EXPECT_EQ(tracks.all().size(), 2U);
}

TEST(Tracking, ExcludesSingletons)
{
  TrackStore tracks;
  tracks.add_frame(1, {detection(0)});
  EXPECT_FALSE(tracks.is_confirmed(tracks.all().front()));
}

TEST(Tracking, RepeatedTimestampDoesNotIncreaseCount)
{
  TrackStore tracks;
  tracks.add_frame(42, {detection(0)});
  tracks.add_frame(42, {detection(.1), detection(3)});
  ASSERT_EQ(tracks.all().size(), 1U);
  EXPECT_EQ(tracks.all()[0].observations, 1U);
  EXPECT_FALSE(tracks.is_confirmed(tracks.all()[0]));
}

TEST(Tracking, InitiallySeparateFragmentsMergeWhenMeansConverge)
{
  TrackStore tracks;
  tracks.add_frame(1, {detection(0, .6)});
  tracks.add_frame(2, {detection(.7, .8)});
  tracks.add_frame(3, {detection(.6, 1.0)});
  ASSERT_EQ(tracks.all().size(), 2U);
  tracks.add_frame(4, {detection(.2, 1.2)});
  ASSERT_EQ(tracks.all().size(), 1U);
  const auto & merged = tracks.all().front();
  EXPECT_EQ(merged.id, 0U);
  EXPECT_EQ(merged.evidence.size(), 4U);
  EXPECT_EQ(merged.observations, 4U);
  EXPECT_NEAR(merged.mean.x, .375, 1e-12);
  EXPECT_NEAR(merged.mean.z, .9, 1e-12);
  EXPECT_EQ(tracks.retired_ids(), std::vector<std::size_t>{1});
  const auto deleted = warehouse_search::track_delete_markers(
    tracks.retired_ids().front(), builtin_interfaces::msg::Time{});
  EXPECT_EQ(deleted[0].action, visualization_msgs::msg::Marker::DELETE);
  EXPECT_EQ(deleted[0].ns, "people");
  EXPECT_EQ(deleted[0].id, 2);
  EXPECT_EQ(deleted[1].action, visualization_msgs::msg::Marker::DELETE);
  EXPECT_EQ(deleted[1].ns, "people_labels");
  EXPECT_EQ(deleted[1].id, 3);
}

TEST(Tracking, SimultaneouslyDetectedNearbyPeopleStaySeparate)
{
  TrackStore tracks;
  tracks.add_frame(1, {detection(0, 1, 10, .9), detection(.4, 1, 30, .9)});
  tracks.add_frame(2, {detection(.31, 1, 30, .9), detection(.09, 1, 10, .9)});
  ASSERT_EQ(tracks.all().size(), 2U);
  EXPECT_TRUE(tracks.is_confirmed(tracks.all()[0]));
  EXPECT_TRUE(tracks.is_confirmed(tracks.all()[1]));
  EXPECT_TRUE(tracks.retired_ids().empty());
}

TEST(Tracking, AssignmentMaximizesMatchedDetectionsBeforeDistance)
{
  TrackStore tracks;
  tracks.add_frame(1, {detection(0, 1, 10, .9), detection(.85, 1, 30, .9)});
  tracks.add_frame(2, {detection(.4, 1, 30, .9), detection(-.3, 1, 10, .9)});
  ASSERT_EQ(tracks.all().size(), 2U);
  EXPECT_NEAR(tracks.all()[0].mean.x, -.15, 1e-12);
  EXPECT_NEAR(tracks.all()[1].mean.x, .625, 1e-12);
}

TEST(Tracking, CoLocatedOverlappingBoxesDoNotDoubleCountAnImage)
{
  TrackStore tracks;
  tracks.add_frame(1, {detection(0, 1, 10, .9), detection(.2, 2, 10, .9)});
  ASSERT_EQ(tracks.all().size(), 1U);
  EXPECT_EQ(tracks.all()[0].observations, 1U);
  EXPECT_DOUBLE_EQ(tracks.all()[0].mean.z, 1.);
  EXPECT_FALSE(tracks.is_confirmed(tracks.all()[0]));
}

TEST(Tracking, MergeCannotChainAcrossEndpointsOutsideGate)
{
  TrackStore tracks;
  tracks.add_frame(1, {detection(0), detection(.375), detection(.75)});
  tracks.add_frame(2, {detection(.3)});
  tracks.add_frame(3, {detection(.32)});
  tracks.consolidate();
  ASSERT_EQ(tracks.all().size(), 2U);
  EXPECT_LT(tracks.all()[1].mean.x - tracks.all()[0].mean.x, .6);
  EXPECT_EQ(tracks.retired_ids().size(), 1U);
}

TEST(Tracking, AFragmentKeepsItsSeparationEvidenceWhenMerged)
{
  TrackStore tracks;
  tracks.add_frame(1, {detection(-.65)});
  tracks.add_frame(2, {detection(0, 1, 10, .9), detection(.4, 1, 30, .9)});
  ASSERT_EQ(tracks.all().size(), 3U);
  tracks.add_frame(3, {detection(-.35)});
  ASSERT_EQ(tracks.all().size(), 2U);
  for (std::int64_t stamp = 4; stamp < 12; ++stamp) {
    tracks.add_frame(stamp, {detection(-.05)});
  }
  tracks.consolidate();
  ASSERT_EQ(tracks.all().size(), 2U);
  EXPECT_EQ(tracks.all()[0].observations, 11U);
  EXPECT_EQ(tracks.all()[0].simultaneous.count(2), 1U);
  EXPECT_EQ(tracks.all()[1].observations, 1U);
  EXPECT_EQ(tracks.all()[1].id, 2U);
}

TEST(Tracking, BaselineRetainsSequentialAssociationAndNeverConsolidates)
{
  TrackStore tracks(.6, {2, true});
  tracks.add_frame(1, {detection(0, 1, 10, .9), detection(.4, 1, 30, .9)});
  tracks.add_frame(2, {detection(.7)});
  tracks.add_frame(3, {detection(.3)});
  tracks.consolidate();
  ASSERT_EQ(tracks.all().size(), 2U);
  EXPECT_TRUE(tracks.retired_ids().empty());
}

TEST(Tracking, ConfirmationThresholdAndDistinctViewsUseDistinctImages)
{
  TrackStore tracks(.6, {3, false, warehouse_search::Weighting::uniform, 2});
  auto view = detection(0);
  view.camera_position = {3, 0, 1};
  tracks.add_frame(1, {view});
  tracks.add_frame(2, {view});
  EXPECT_FALSE(tracks.is_confirmed(tracks.all().front()));
  tracks.add_frame(3, {view});
  EXPECT_FALSE(tracks.is_confirmed(tracks.all().front()));
  view.camera_position = {3, 1, 1};
  tracks.add_frame(4, {view});
  EXPECT_TRUE(tracks.is_confirmed(tracks.all().front()));
  EXPECT_THROW(TrackStore(.6, 1), std::invalid_argument);
}

TEST(Tracking, WeightedMergeKeepsPerObservationWeights)
{
  TrackStore tracks(.6, {2, false, warehouse_search::Weighting::depth_quality});
  auto near = detection(0), far = detection(.7);
  near.depth.depth = 3;
  far.depth.depth = 6;
  tracks.add_frame(1, {near});
  tracks.add_frame(2, {far});
  near.position.x = .25;
  tracks.add_frame(3, {near});
  ASSERT_EQ(tracks.all().size(), 1U);
  EXPECT_NEAR(tracks.all()[0].mean.x, (.8 * .25 + .5 * .7) / (1.6 + .5), 1e-12);
}

TEST(Depth, ForegroundWinsOverBackgroundButNotAnIsolatedNearOutlier)
{
  std::vector<float> depth(100, 12);
  for (int y = 2; y < 8; ++y) {
    for (int x = 2; x < 8; ++x) {depth[y * 10 + x] = 4;}
  }
  depth[0] = 1;
  depth[1] = std::numeric_limits<float>::infinity();
  const auto plain = warehouse_search::measure_depth(
    depth, 10, 10, {0, 0, 10, 10}, .3, 100, 20, .25, false);
  const auto foreground = warehouse_search::measure_depth(
    depth, 10, 10, {0, 0, 10, 10}, .3, 100, 20, .25, true);
  ASSERT_TRUE(plain.depth);
  ASSERT_TRUE(foreground.depth);
  EXPECT_DOUBLE_EQ(*plain.depth, 12);
  EXPECT_DOUBLE_EQ(*foreground.depth, 4);
  EXPECT_EQ(foreground.valid, 99U);
  EXPECT_EQ(foreground.selected_pixels, 36U);
  EXPECT_EQ(foreground.selected_mad, 0.);
}

TEST(Diagnostics, ObservationRoundTripRetainsTrackingInputs)
{
  auto expected = detection(.125, .8, 33, .91);
  expected.stamp = 101;
  expected.camera_position = {2, -1, .7};
  expected.depth = {29, 30, 7, .82, 23, .12, 5.9};
  std::stringstream log;
  warehouse_search::write_observation(log, expected);
  std::string type;
  log >> type;
  Observation actual;
  ASSERT_TRUE(warehouse_search::read_observation(log, actual));
  EXPECT_EQ(type, "obs");
  EXPECT_EQ(actual.stamp, expected.stamp);
  EXPECT_DOUBLE_EQ(actual.position.x, expected.position.x);
  EXPECT_DOUBLE_EQ(actual.box.center_x, expected.box.center_x);
  EXPECT_DOUBLE_EQ(actual.confidence, expected.confidence);
  EXPECT_EQ(actual.depth.depth, expected.depth.depth);
  EXPECT_EQ(actual.depth.selected_pixels, expected.depth.selected_pixels);
  EXPECT_DOUBLE_EQ(actual.camera_position.y, expected.camera_position.y);
}

TEST(Runtime, UsesCompletedFreshAcquisitionsOnceAndHonorsBothDeadlines)
{
  using namespace warehouse_search;
  CompletedFrames frames{{90, {.1, true}}, {101, {}}, {110, {.2, false}}, {160, {.1, true}}};
  frames.try_emplace(101, CompletedFrame{.3, true});
  EXPECT_EQ(fresh_frames(frames, 100, 150), 2U);
  EXPECT_FALSE(saw_boxes(frames, 100, 150));
  EXPECT_EQ(fresh_frame_span(frames, 100, 150), 9);
  EXPECT_EQ(fresh_frame_span(frames, 150, 160), 0);
  EXPECT_EQ(fresh_frame_span(frames, 170, 150), 0);
  EXPECT_TRUE(saw_boxes(frames, 100, 160));
  EXPECT_EQ(observation_decision(.4, .5, 1.5, 3, 3), ObservationDecision::waiting);
  EXPECT_EQ(observation_decision(.5, .5, 1.5, 3, 3), ObservationDecision::complete);
  EXPECT_EQ(observation_decision(1.5, .5, 1.5, 2, 3), ObservationDecision::timeout);
}

TEST(Runtime, SweepPrefersShortDirectionAndRequiresAcquisitionCoverage)
{
  using namespace warehouse_search;
  EXPECT_NEAR(scan_arc(0., {0., -.9, -1.6}, false), -1.8, 1e-9);
  EXPECT_NEAR(scan_arc(0., {0., -.9, -1.6}, true), -kTurn, 1e-9);
  EXPECT_NEAR(scan_arc(3.1, {3.1, -3.}, false), kTurn - 6.1 + .2, 1e-9);
  CompletedFrames frames{{1, {0.}}, {2, {-.15}}, {3, {.25}}, {4, {}}, {5, {.4}}, {8, {.2}}};
  EXPECT_TRUE(sector_observed(frames, 2, 5, 0., 2));
  EXPECT_FALSE(sector_observed(frames, 3, 8, 0., 2));
  EXPECT_FALSE(sector_observed(frames, 2, 5, 0., 3));
}

TEST(Tracking, OneOffSeparationExpiresButRepeatedCoDetectionPersists)
{
  warehouse_search::TrackingOptions options;
  options.separation_frames = 2;
  options.separation_hold_frames = 4;
  for (bool repeat : {false, true}) {
    TrackStore tracks(.6, options);
    const auto first = detection(0, .9, 20, .90);
    const auto second = detection(.44, .9, 60, .90);
    tracks.add_frame(1, {first, second});
    ASSERT_EQ(tracks.all().size(), 2U);
    EXPECT_STREQ(tracks.assess_merge(tracks.all()[0], tracks.all()[1]).verdict,
      "simultaneous_provisional");
    // A redelivery cannot turn one image into durable evidence.
    tracks.add_frame(1, {first, second});
    if (repeat) {tracks.add_frame(2, {first, second});}
    for (std::int64_t stamp = 3; stamp <= 6; ++stamp) {
      tracks.add_frame(stamp, {first});
    }
    if (repeat) {
      ASSERT_EQ(tracks.all().size(), 2U);
      const auto report = tracks.assess_merge(tracks.all()[0], tracks.all()[1]);
      EXPECT_STREQ(report.verdict, "simultaneous_supported");
      EXPECT_EQ(report.simultaneous_frames, 2U);
      std::stringstream diagnostics;
      tracks.write_merge_diagnostics(diagnostics, 6);
      EXPECT_NE(diagnostics.str().find("shared_timestamps=2"), std::string::npos);
    } else {
      ASSERT_EQ(tracks.all().size(), 1U);
      EXPECT_EQ(tracks.all().front().id, 0U);
      EXPECT_EQ(tracks.all().front().observations, 5U);
    }
  }
}

TEST(Tracking, FragmentAnchorReasonRemainsAuditable)
{
  TrackStore tracks;
  tracks.add_frame(1, {detection(0), detection(.375), detection(.75)});
  tracks.add_frame(2, {detection(.3)});
  tracks.add_frame(3, {detection(.32)});
  ASSERT_EQ(tracks.all().size(), 2U);
  const auto report = tracks.assess_merge(tracks.all()[0], tracks.all()[1]);
  EXPECT_LT(report.distance, .6);
  EXPECT_GT(report.greatest_fragment_distance, .6);
  EXPECT_STREQ(report.verdict, "fragment_anchor");
}

TEST(Tracking, OppositeSurfacesAssociateAfterCenterCorrection)
{
  warehouse_search::TrackingOptions options;
  options.surface_to_center_fraction = .31;
  TrackStore refined;
  TrackStore experimental(.6, options);
  auto left = detection(-.35, .9, 20, .9);
  left.camera_position = {-3., 0., .25};
  left.projected_width = .52;
  auto right = left;
  right.position.x = .35;
  right.camera_position.x = 3.;
  for (auto * tracks : {&refined, &experimental}) {
    for (std::int64_t stamp = 1; stamp <= 3; ++stamp) {tracks->add_frame(stamp, {left});}
    for (std::int64_t stamp = 4; stamp <= 6; ++stamp) {tracks->add_frame(stamp, {right});}
  }
  ASSERT_EQ(refined.all().size(), 2U);
  ASSERT_EQ(experimental.all().size(), 1U);
  EXPECT_NEAR(experimental.all()[0].mean.x, 0., 1e-12);
  EXPECT_EQ(experimental.all()[0].observations, 6U);
  // 0.7 m was outside the gate. The correction changes the observation, not the gate.
  right.position.x = 1.2;
  experimental.add_frame(7, {right});
  EXPECT_EQ(experimental.all().size(), 2U);
}

TEST(Tracking, CoherentMeasurementsCanSupersedeOldFragmentAnchors)
{
  warehouse_search::TrackingOptions options;
  options.revisable_fragment_evidence = 5;
  TrackStore refined;
  TrackStore experimental(.6, options);
  for (auto * tracks : {&refined, &experimental}) {
    tracks->add_frame(1, {detection(0), detection(.375), detection(.75)});
    for (std::int64_t stamp = 2; stamp <= 8; ++stamp) {
      tracks->add_frame(stamp, {detection(stamp % 2 == 0 ? .30 : .76)});
    }
    ASSERT_EQ(tracks->all().size(), 2U);
    EXPECT_STREQ(tracks->assess_merge(tracks->all()[0], tracks->all()[1]).verdict,
      "fragment_anchor");
    tracks->add_frame(9, {detection(.76)});
  }
  EXPECT_EQ(refined.all().size(), 2U);
  ASSERT_EQ(experimental.all().size(), 1U);
  EXPECT_EQ(experimental.all()[0].observations, 9U);
}

TEST(Tracking, RepeatedDistinctBoxesStillProtectNearbyTracks)
{
  warehouse_search::TrackingOptions options;
  options.surface_to_center_fraction = .31;
  options.revisable_fragment_evidence = 5;
  options.separation_frames = 2;
  TrackStore tracks(.6, options);
  auto first = detection(0., .9, 20, .9);
  auto second = detection(.35, .9, 60, .9);
  first.camera_position = second.camera_position = {0., -4., .25};
  first.projected_width = second.projected_width = .52;
  for (std::int64_t stamp = 1; stamp <= 6; ++stamp) {
    tracks.add_frame(stamp, {first, second});
  }
  ASSERT_EQ(tracks.all().size(), 2U);
  EXPECT_STREQ(tracks.assess_merge(tracks.all()[0], tracks.all()[1]).verdict,
    "simultaneous_supported");
}

TEST(Confirmation, StrongBriefOcclusionAndPersistentLowSmallObject)
{
  warehouse_search::TrackingOptions options{5, false, warehouse_search::Weighting::depth_quality, 2};
  options.confirmation.enabled = true;
  TrackStore tracker(.6, options);
  auto partial = detection(0, .91, 10, .85);
  partial.projected_height = .56;
  partial.depth = {400, 400, 3., .05, 280, .05, 3.};
  auto furniture = partial;
  furniture.position = {3., 0., .41};
  furniture.projected_height = .71;
  furniture.confidence = .95;
  tracker.add_frame(1, {partial, furniture});
  EXPECT_FALSE(tracker.is_confirmed(tracker.all().front()));
  tracker.add_frame(2, {partial, furniture});
  for (std::int64_t stamp = 3; stamp < 12; ++stamp) {
    furniture.camera_position.y = static_cast<double>(stamp % 2);
    tracker.add_frame(stamp, {furniture});
  }
  ASSERT_EQ(tracker.all().size(), 2U);
  EXPECT_TRUE(tracker.is_confirmed(tracker.all()[0]));
  EXPECT_FALSE(tracker.is_confirmed(tracker.all()[1]));
}

TEST(Confirmation, WeakerDistantSampleNeedsCoherentIndependentViews)
{
  warehouse_search::TrackingOptions options{5, false, warehouse_search::Weighting::depth_quality, 2};
  options.confirmation.enabled = true;
  TrackStore tracker(.6, options);
  auto distant = detection(0, .88, 10, .63);
  distant.depth = {400, 400, 8.7, .1, 300, .1, 8.7};
  distant.camera_position = {-8.7, 0., .25};
  for (std::int64_t stamp = 1; stamp <= 5; ++stamp) {tracker.add_frame(stamp, {distant});}
  EXPECT_FALSE(tracker.is_confirmed(tracker.all().front()));
  distant.camera_position.y = 1.1;
  distant.depth.selected_mad = .4;
  tracker.add_frame(6, {distant});
  EXPECT_FALSE(tracker.is_confirmed(tracker.all().front()));
  distant.depth.selected_mad = .12;
  tracker.add_frame(7, {distant});
  EXPECT_TRUE(tracker.is_confirmed(tracker.all().front()));
}

TEST(Confirmation, PersistentModerateOcclusionCanConfirmFromOneView)
{
  warehouse_search::TrackingOptions options{5, false, warehouse_search::Weighting::uniform, 2};
  options.confirmation.enabled = true;
  TrackStore tracker(.6, options);
  auto partial = detection(0, .69, 15, .67);
  partial.projected_height = .6;
  partial.depth = {400, 400, 3., .04, 320, .04, 3.};
  for (std::int64_t stamp = 1; stamp < 5; ++stamp) {tracker.add_frame(stamp, {partial});}
  EXPECT_FALSE(tracker.is_confirmed(tracker.all().front()));
  tracker.add_frame(5, {partial});
  EXPECT_TRUE(tracker.is_confirmed(tracker.all().front()));
}

TEST(Confirmation, DistantStrongVotesNeedIndependentViews)
{
  warehouse_search::TrackingOptions options{5, false, warehouse_search::Weighting::uniform, 2};
  options.confirmation.enabled = true;
  options.confirmation.single_view_strong_max_depth_m = 8.;
  TrackStore tracker(.6, options);
  auto near = detection(0., .91, 10., .88);
  near.projected_height = .60;
  near.depth = {400, 400, 4., .03, 320, .03, 4.};
  near.camera_position = {-4., 0., .25};
  auto far = near;
  far.position.x = 4.;
  far.box.center_x = 80.;
  far.depth = {400, 400, 9., .03, 320, .03, 9.};
  far.camera_position = {-5., 0., .25};
  tracker.add_frame(1, {near, far});
  tracker.add_frame(2, {near, far});
  ASSERT_EQ(tracker.all().size(), 2U);
  EXPECT_TRUE(tracker.is_confirmed(tracker.all()[0]));
  for (std::int64_t stamp = 3; stamp <= 8; ++stamp) {tracker.add_frame(stamp, {far});}
  EXPECT_FALSE(tracker.is_confirmed(tracker.all()[1]));
  far.camera_position.y += 1.2;
  tracker.add_frame(9, {far});
  EXPECT_TRUE(tracker.is_confirmed(tracker.all()[1]));
}

TEST(Confirmation, OversizedProjectedBoxNeedsIndependentViews)
{
  warehouse_search::TrackingOptions options{5, false, warehouse_search::Weighting::uniform, 2};
  options.confirmation.enabled = true;
  options.confirmation.single_view_max_projected_height_m = 3.;
  TrackStore tracker(.6, options);
  auto oversized = supported_detection(0.);
  oversized.projected_height = 4.5;
  tracker.add_frame(1, {oversized});
  tracker.add_frame(2, {oversized});
  EXPECT_FALSE(tracker.is_confirmed(tracker.all().front()));

  // Cropped boxes from another view can still furnish corroboration.
  auto clipped = supported_detection(0., 0., -4.);
  clipped.projected_height = .6;
  tracker.add_frame(3, {clipped});
  ASSERT_EQ(tracker.all().size(), 1U);
  EXPECT_TRUE(tracker.is_confirmed(tracker.all().front()));
}

TEST(Confirmation, RadialCameraMotionDoesNotSupplyAnIndependentView)
{
  auto options = suppression_options();
  options.suppression.enabled = false;
  options.viewpoint_assessment = warehouse_search::ViewpointAssessment::angular_lateral;
  TrackStore tracker(.6, options);
  auto far = supported_detection(0., -13.5, 0., 20., .7);
  far.depth.depth = 13.5;
  for (std::int64_t stamp = 1; stamp <= 7; ++stamp) {tracker.add_frame(stamp, {far});}
  far.camera_position = {-12.735, .055, .25};
  tracker.add_frame(8, {far});
  ASSERT_EQ(tracker.all().size(), 1U);
  EXPECT_FALSE(tracker.is_confirmed(tracker.all().front()));
  far.camera_position = {-12.735, 1.3, .25};
  tracker.add_frame(9, {far});
  EXPECT_TRUE(tracker.is_confirmed(tracker.all().front()));
}

TEST(Confirmation, AngularViewsPreserveStrongSingleViewConfirmation)
{
  auto options = suppression_options();
  options.suppression.enabled = false;
  options.viewpoint_assessment = warehouse_search::ViewpointAssessment::angular_lateral;
  TrackStore tracker(.6, options);
  auto brief = supported_detection(0.);
  brief.projected_height = .6;
  tracker.add_frame(1, {brief});
  EXPECT_FALSE(tracker.is_confirmed(tracker.all().front()));
  tracker.add_frame(2, {brief});
  EXPECT_TRUE(tracker.is_confirmed(tracker.all().front()));
}

TEST(Confirmation, AuditIdentifiesActualViewpointWitnessesBelowBearingGroupThreshold)
{
  auto options = suppression_options();
  options.suppression.enabled = false;
  options.viewpoint_assessment = warehouse_search::ViewpointAssessment::angular_lateral;
  TrackStore tracker(.6, options);
  auto distant = supported_detection(0., -9., 0., 100., .62);
  distant.depth.depth = 9.;
  for (std::int64_t stamp = 1; stamp <= 4; ++stamp) {tracker.add_frame(stamp, {distant});}
  distant.camera_position.y = 4.8;
  tracker.add_frame(5, {distant});
  ASSERT_EQ(tracker.all().size(), 1U);
  ASSERT_TRUE(tracker.is_confirmed(tracker.all().front()));
  EXPECT_EQ(tracker.classify(tracker.all().front()).independent_bearings, 1U);
  std::ostringstream log;
  tracker.write_confirmation_diagnostics(log, tracker.all().front(), 5);
  const auto text = log.str();
  EXPECT_NE(text.find("reason=ordinary_views geometry=angular qualifying=5 viewpoint_witnesses=2"),
    std::string::npos);
  EXPECT_NE(text.find("confirmation_vote 5 0 1 0 depth_m=9"), std::string::npos);
  EXPECT_NE(text.find("confirmation_vote 5 0 5 0 depth_m=9"), std::string::npos);
  EXPECT_NE(text.find("confirmation_baseline 5 0 bearing_change_deg="), std::string::npos);
}

TEST(Confirmation, ResolvedLateralEvidenceRetainsWidelySeparatedDistantViews)
{
  auto options = suppression_options();
  options.suppression.enabled = false;
  options.viewpoint_assessment = warehouse_search::ViewpointAssessment::resolved_lateral;
  auto far = supported_detection(0., -12., 0., 160., .62);
  far.box.width = 8.;
  far.depth.depth = 12.;
  far.projection = warehouse_search::legacy_projection(far, 320, 240);
  auto moved = far;
  moved.camera_position.y = 2.;
  moved.projection = warehouse_search::legacy_projection(moved, 320, 240);
  TrackStore lateral(.6, options);
  for (std::int64_t stamp = 1; stamp <= 4; ++stamp) {lateral.add_frame(stamp, {far});}
  lateral.add_frame(5, {moved});
  EXPECT_FALSE(lateral.is_confirmed(lateral.all().front()));
  auto near = supported_detection(0., -5., 1., 160., .62);
  near.box.width = 22.;
  near.depth.depth = 5.;
  near.projection = warehouse_search::legacy_projection(near, 320, 240);
  lateral.add_frame(6, {near});
  EXPECT_TRUE(lateral.is_confirmed(lateral.all().front()));

  TrackStore wide(.6, options);
  for (std::int64_t stamp = 1; stamp <= 4; ++stamp) {wide.add_frame(stamp, {far});}
  moved.camera_position = {0., -12., .25};
  moved.projection = warehouse_search::legacy_projection(moved, 320, 240);
  wide.add_frame(5, {moved});
  EXPECT_TRUE(wide.is_confirmed(wide.all().front()));
}

TEST(Confirmation, ViewingRangeDistinguishesOffAxisFromCenteredSingleView)
{
  auto options = suppression_options();
  options.suppression.enabled = false;
  options.viewpoint_assessment = warehouse_search::ViewpointAssessment::resolved_lateral;
  TrackStore optical_depth(.6, options);
  options.confirmation.single_view_assessment = warehouse_search::SingleViewAssessment::range;
  TrackStore range(.6, options);
  auto off_axis = supported_detection(0., -7.5, -4.);
  off_axis.depth.depth = 7.5;  // Optical Z is below 8 m, but the viewing range is above it.
  for (std::int64_t stamp = 1; stamp <= 2; ++stamp) {
    optical_depth.add_frame(stamp, {off_axis});
    range.add_frame(stamp, {off_axis});
  }
  ASSERT_EQ(range.all().size(), 1U);
  EXPECT_TRUE(optical_depth.is_confirmed(optical_depth.all().front()));
  EXPECT_FALSE(range.is_confirmed(range.all().front()));

  TrackStore centered(.6, options);
  off_axis.camera_position.y = 0.;
  off_axis.projected_height = .65;  // A brief partially occluded view.
  centered.add_frame(1, {off_axis});
  EXPECT_FALSE(centered.is_confirmed(centered.all().front()));
  centered.add_frame(2, {off_axis});
  EXPECT_TRUE(centered.is_confirmed(centered.all().front()));
}

TEST(Confirmation, SingleViewCovarianceUsesMeasurementPrecision)
{
  auto options = suppression_options();
  options.suppression.enabled = false;
  options.confirmation.single_view_assessment = warehouse_search::SingleViewAssessment::uncertainty;
  TrackStore tracker(.6, options);
  auto detection = supported_detection(0., -4., 0., 160.);
  detection.box.width = 9.;
  detection.projection = warehouse_search::legacy_projection(detection, 320, 240);
  ASSERT_GT(warehouse_search::transverse_uncertainty(detection), .22);
  for (std::int64_t stamp = 1; stamp <= 7; ++stamp) {tracker.add_frame(stamp, {detection});}
  EXPECT_FALSE(tracker.is_confirmed(tracker.all().front()));
  detection.box.width = 25.;
  detection.projection = warehouse_search::legacy_projection(detection, 320, 240);
  tracker.add_frame(8, {detection});
  EXPECT_FALSE(tracker.is_confirmed(tracker.all().front()));
  tracker.add_frame(9, {detection});
  EXPECT_TRUE(tracker.is_confirmed(tracker.all().front()));
}

TEST(Confirmation, GroupedCovariancePreservesComplementaryDistantViews)
{
  auto options = suppression_options();
  options.suppression.enabled = false;
  options.viewpoint_assessment = warehouse_search::ViewpointAssessment::resolved_lateral;
  options.confirmation.angular_uncertainty = warehouse_search::AngularUncertainty::grouped;
  auto first = supported_detection(0., -12., 0., 160., .62);
  first.depth.depth = 12.;
  first.depth.median = 12.;
  first.box.width = 8.;
  first.projection = warehouse_search::legacy_projection(first, 320, 240);
  auto cross = first;
  cross.camera_position = {0., -12., .25};
  cross.projection = warehouse_search::legacy_projection(cross, 320, 240);

  TrackStore uncertain(.6, options);
  for (std::int64_t stamp = 1; stamp <= 8; ++stamp) {uncertain.add_frame(stamp, {first});}
  uncertain.add_frame(9, {cross});
  ASSERT_EQ(uncertain.all().size(), 1U);
  EXPECT_FALSE(uncertain.is_confirmed(uncertain.all().front()));
  EXPECT_EQ(uncertain.all().front().observations, 9U);

  // Two perpendicular rays still exceed the single-view transverse limit,
  // while their complementary depth axes give a precise XY intersection.
  first.box.width = cross.box.width = 12.;
  first.projection = warehouse_search::legacy_projection(first, 320, 240);
  cross.projection = warehouse_search::legacy_projection(cross, 320, 240);
  ASSERT_GT(warehouse_search::transverse_uncertainty(first), .22);
  TrackStore complementary(.6, options);
  for (std::int64_t stamp = 1; stamp <= 4; ++stamp) {complementary.add_frame(stamp, {first});}
  complementary.add_frame(5, {cross});
  EXPECT_TRUE(complementary.is_confirmed(complementary.all().front()));
}

TEST(Estimation, GroupedUncertaintyDoesNotShrinkWithRepeatedSameView)
{
  const auto first = supported_detection(0.);
  const auto cross = supported_detection(0., 0., -4.);
  std::vector<const Observation *> repeated(50, &first);
  const auto once = warehouse_search::grouped_uncertainty({&first}, first.position);
  const auto burst = warehouse_search::grouped_uncertainty(repeated, first.position);
  ASSERT_TRUE(once);
  ASSERT_TRUE(burst);
  EXPECT_EQ(burst->groups, 1U);
  EXPECT_NEAR(burst->covariance.xx, once->covariance.xx, 1e-12);
  auto no_ray = first;
  no_ray.camera_position = first.position;
  repeated.push_back(&no_ray);
  repeated.push_back(&cross);
  const auto diverse = warehouse_search::grouped_uncertainty(repeated, first.position);
  ASSERT_TRUE(diverse);
  EXPECT_EQ(diverse->groups, 2U);
  EXPECT_LT(diverse->covariance.xx, burst->covariance.xx);
  EXPECT_NEAR(warehouse_search::independent_pair_uncertainty(
    warehouse_search::measurement_covariance(first), warehouse_search::measurement_covariance(cross)),
    warehouse_search::major_axis_uncertainty(diverse->covariance), 1e-12);
}

TEST(Confirmation, RotatedMapBoundsKeepOutsideTrackTentative)
{
  TrackStore tracker(.6, warehouse_search::TrackingOptions{});
  const auto near_edge = supported_detection(.01);
  const auto outside = supported_detection(1.);
  tracker.add_frame(1, {near_edge, outside});
  tracker.add_frame(2, {near_edge, outside});
  ASSERT_EQ(tracker.all().size(), 2U);
  ASSERT_TRUE(tracker.is_confirmed(tracker.all()[1]));

  tracker.set_map_bounds({.1, -1., std::acos(-1.) / 2., 2., 2.});
  EXPECT_TRUE(tracker.is_confirmed(tracker.all()[0]));
  EXPECT_FALSE(tracker.is_confirmed(tracker.all()[1]));
  EXPECT_STREQ(tracker.classify(tracker.all()[1]).reason, "outside_map_bounds");
}

TEST(Suppression, WeakOneDirectionClusterNearEstablishedTrackIsReversible)
{
  TrackStore tracker(.6, suppression_options());
  const auto main = supported_detection(0.);
  const auto fragment = supported_detection(.75);
  for (std::int64_t stamp = 1; stamp <= 105; ++stamp) {tracker.add_frame(stamp, {main});}
  for (std::int64_t stamp = 106; stamp <= 108; ++stamp) {tracker.add_frame(stamp, {fragment});}
  ASSERT_EQ(tracker.all().size(), 2U);
  EXPECT_EQ(tracker.classify(tracker.all()[1]).classification,
    warehouse_search::TrackClassification::suppressed);
  EXPECT_EQ(tracker.classify(tracker.all()[1]).influenced_by, 0U);
  EXPECT_TRUE(tracker.is_confirmed(tracker.all()[0]));
  EXPECT_FALSE(tracker.is_confirmed(tracker.all()[1]));

  auto independent = fragment;
  independent.camera_position = {.75, -4., .25};
  tracker.add_frame(109, {independent});
  const auto promoted = tracker.classify(tracker.all()[1]);
  EXPECT_EQ(promoted.classification, warehouse_search::TrackClassification::confirmed);
  EXPECT_STREQ(promoted.reason, "independent_bearings");
}

TEST(Suppression, ReliableSimultaneousDetectionsProtectFewObservationPerson)
{
  TrackStore tracker(.6, suppression_options());
  auto main = supported_detection(0., -4., 0., 10.);
  auto partial = supported_detection(.75, -4., 0., 60., .67);
  partial.projected_height = .60;
  for (std::int64_t stamp = 1; stamp <= 103; ++stamp) {tracker.add_frame(stamp, {main});}
  for (std::int64_t stamp = 104; stamp <= 108; ++stamp) {
    tracker.add_frame(stamp, {main, partial});
  }
  ASSERT_EQ(tracker.all().size(), 2U);
  const auto assessment = tracker.classify(tracker.all()[1]);
  EXPECT_EQ(tracker.all()[1].observations, 5U);
  EXPECT_EQ(assessment.classification, warehouse_search::TrackClassification::confirmed);
  EXPECT_STREQ(assessment.reason, "simultaneous_distinct");
  EXPECT_EQ(assessment.simultaneous_frames, 5U);
}

TEST(Suppression, ComparableSupportAndIsolatedBriefTracksRemainReportable)
{
  TrackStore tracker(.6, suppression_options());
  const auto first = supported_detection(0.);
  const auto second = supported_detection(.75);
  for (std::int64_t stamp = 1; stamp <= 20; ++stamp) {tracker.add_frame(stamp, {first});}
  for (std::int64_t stamp = 21; stamp <= 30; ++stamp) {tracker.add_frame(stamp, {second});}
  auto isolated = supported_detection(3.);
  tracker.add_frame(31, {isolated});
  tracker.add_frame(32, {isolated});
  ASSERT_EQ(tracker.all().size(), 3U);
  EXPECT_EQ(tracker.classify(tracker.all()[1]).classification,
    warehouse_search::TrackClassification::confirmed);
  EXPECT_STREQ(tracker.classify(tracker.all()[1]).reason, "relative_support");
  EXPECT_EQ(tracker.classify(tracker.all()[2]).classification,
    warehouse_search::TrackClassification::confirmed);
  EXPECT_STREQ(tracker.classify(tracker.all()[2]).reason, "no_established_neighbor");
}

TEST(Suppression, LaterEstablishedNeighborCanDemoteEarlierCandidate)
{
  TrackStore tracker(.6, suppression_options());
  const auto early = supported_detection(.75);
  tracker.add_frame(1, {early});
  tracker.add_frame(2, {early});
  ASSERT_TRUE(tracker.is_confirmed(tracker.all()[0]));
  const auto later = supported_detection(0.);
  for (std::int64_t stamp = 3; stamp <= 30; ++stamp) {tracker.add_frame(stamp, {later});}
  ASSERT_EQ(tracker.all().size(), 2U);
  EXPECT_EQ(tracker.classify(tracker.all()[0]).classification,
    warehouse_search::TrackClassification::suppressed);
  EXPECT_EQ(tracker.classify(tracker.all()[0]).influenced_by, 1U);
  EXPECT_EQ(tracker.classify(tracker.all()[1]).classification,
    warehouse_search::TrackClassification::confirmed);
}

TEST(Suppression, SuppressedTrackCannotCascadeIntoAnotherCandidate)
{
  TrackStore tracker(.6, suppression_options());
  const auto established = supported_detection(0.);
  const auto secondary = supported_detection(.75);
  const auto separate = supported_detection(1.5);
  for (std::int64_t stamp = 1; stamp <= 30; ++stamp) {tracker.add_frame(stamp, {established});}
  tracker.add_frame(31, {secondary});
  tracker.add_frame(32, {secondary});
  tracker.add_frame(33, {separate});
  tracker.add_frame(34, {separate});
  ASSERT_EQ(tracker.all().size(), 3U);
  EXPECT_EQ(tracker.classify(tracker.all()[1]).classification,
    warehouse_search::TrackClassification::suppressed);
  EXPECT_EQ(tracker.classify(tracker.all()[2]).classification,
    warehouse_search::TrackClassification::confirmed);
  EXPECT_FALSE(tracker.classify(tracker.all()[2]).influenced_by);
}

TEST(Suppression, NearbyClusterWithRepeatedDistinctBoxesRemainsSeparate)
{
  TrackStore tracker(.6, suppression_options());
  const auto a = supported_detection(0., -4., 0., 10.);
  const auto b = supported_detection(.35, -4., 0., 40.);
  const auto c = supported_detection(.75, -4., 0., 70.);
  for (std::int64_t stamp = 1; stamp <= 6; ++stamp) {tracker.add_frame(stamp, {a, b, c});}
  ASSERT_EQ(tracker.all().size(), 3U);
  for (const auto & track : tracker.all()) {
    EXPECT_EQ(tracker.classify(track).classification,
      warehouse_search::TrackClassification::confirmed);
  }
}

TEST(SuppressionV2, DistantLateralFragmentCanExceedOldAbsoluteSupportCutoff)
{
  using warehouse_search::TrackClassification;
  TrackStore tracker(.6, adaptive_suppression_options());
  add_established_person(tracker);
  auto fragment = supported_detection(.9, 0., -14.);
  fragment.depth.depth = 14.;
  fragment.projected_width = .7;  // 0.07 m/pixel at the simulated range.
  for (std::int64_t stamp = 106; stamp <= 122; ++stamp) {
    fragment.camera_position.y = stamp % 2 == 0 ? -14. : -15.;
    tracker.add_frame(stamp, {fragment});
  }
  tracker.consolidate();
  ASSERT_EQ(tracker.all().size(), 2U);
  EXPECT_TRUE(tracker.retired_ids().empty());
  EXPECT_EQ(tracker.all()[0].observations, 105U);
  EXPECT_EQ(tracker.all()[1].evidence.size(), 17U);
  EXPECT_NEAR(tracker.all()[1].mean.x, .9, 1e-12);
  const auto suppressed = tracker.classify(tracker.all()[1]);
  EXPECT_EQ(suppressed.classification, TrackClassification::suppressed);
  EXPECT_NEAR(suppressed.evaluation_radius, .95, 1e-12);
  EXPECT_EQ(suppressed.quality_support, 17U);

  fragment.camera_position = {-14., 0., .25};
  tracker.add_frame(123, {fragment});
  tracker.consolidate();
  const auto promoted = tracker.classify(tracker.all()[1]);
  EXPECT_EQ(promoted.classification, TrackClassification::confirmed);
  EXPECT_STREQ(promoted.reason, "independent_bearings");
}

TEST(SuppressionV2, FineResolutionRadialSeparationAndRadiusCapProtectNearbyPeople)
{
  using warehouse_search::TrackClassification;
  struct Scenario {double offset; double projected_width; bool radial;};
  for (const auto scenario : {Scenario{.65, .08, false}, Scenario{.85, .70, true},
    Scenario{1.2, 1.6, false}})
  {
    TrackStore tracker(.6, adaptive_suppression_options());
    add_established_person(tracker);
    auto other = supported_detection(scenario.offset);
    other.projected_width = scenario.projected_width;
    other.camera_position = scenario.radial ?
      Point3{-4., 0., .25} : Point3{scenario.offset, -4., .25};
    tracker.add_frame(106, {other});
    tracker.add_frame(107, {other});
    ASSERT_EQ(tracker.all().size(), 2U);
    EXPECT_EQ(tracker.classify(tracker.all()[1]).classification, TrackClassification::confirmed)
      << "Separation " << scenario.offset;
    if (scenario.radial) {
      EXPECT_STREQ(tracker.classify(tracker.all()[1]).reason, "insufficient_lateral_evidence");
    }
  }
}

TEST(SuppressionV2, StronglyUnequalNearbyClusterSurvivesReliableCoDetections)
{
  TrackStore tracker(.6, adaptive_suppression_options());
  add_established_person(tracker);
  const auto main = supported_detection(0., 0., -4., 10.);
  auto partially_visible = supported_detection(.35, 0., -4., 40., .67);
  partially_visible.projected_height = .6;
  auto farther = supported_detection(.83, 0., -4., 70.);
  farther.projected_width = .55;
  for (std::int64_t stamp = 106; stamp <= 110; ++stamp) {
    tracker.add_frame(stamp, {main, partially_visible, farther});
  }
  ASSERT_EQ(tracker.all().size(), 3U);
  EXPECT_EQ(tracker.all()[0].observations, 110U);
  for (std::size_t i = 1; i < tracker.all().size(); ++i) {
    EXPECT_EQ(tracker.all()[i].observations, 5U);
    EXPECT_TRUE(tracker.is_confirmed(tracker.all()[i]));
  }
  EXPECT_STREQ(tracker.classify(tracker.all()[2]).reason, "simultaneous_distinct");
}

TEST(Diagnostics, AcceptsLegacyObservationRowsAndStoresProjectedDimensions)
{
  const std::string record = "1 2 3 .8 .9 40 50 25 50 100 120 3 .03 99 .03 3 0 0 .25";
  std::istringstream old_record(record);
  Observation old;
  ASSERT_TRUE(warehouse_search::read_observation(old_record, old));
  EXPECT_DOUBLE_EQ(old.projected_height, 0.);
  std::istringstream new_record(record + " .4 1.55");
  Observation latest;
  ASSERT_TRUE(warehouse_search::read_observation(new_record, latest));
  EXPECT_DOUBLE_EQ(latest.projected_width, .4);
  EXPECT_DOUBLE_EQ(latest.projected_height, 1.55);
}
