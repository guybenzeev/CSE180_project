#include "search/scan_localizer.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using namespace warehouse_search;

namespace
{
constexpr double kResolution = .05;

// 10 x 6 m room. The optional pillar breaks its symmetry.
struct Room
{
  std::size_t width{200}, height{120};
  std::vector<bool> cells;

  explicit Room(bool ends = true)
  : cells(width * height)
  {
    for (std::size_t y = 0; y < height; ++y) {
      for (std::size_t x = 0; x < width; ++x) {
        const bool pillar = x >= 60 && x < 70 && y >= 80 && y < 90;
        cells[y * width + x] = y < 4 || y >= height - 4 ||
          (ends && (x < 4 || x >= width - 4 || pillar));
      }
    }
  }

  DistanceField field() const {return {cells, width, height, kResolution, 0., 0.};}

  std::vector<Point2> scan(const Pose2 & pose) const
  {
    std::vector<Point2> points;
    for (int beam = 0; beam < 180; ++beam) {
      const double angle = beam * std::acos(-1.) / 90.;
      for (double range = .1; range < 12.; range += .005) {
        const auto hit = compose(pose, {range * std::cos(angle), range * std::sin(angle), 0.});
        const auto x = static_cast<int>(std::floor(hit.x / kResolution));
        const auto y = static_cast<int>(std::floor(hit.y / kResolution));
        if (x < 0 || y < 0 || x >= static_cast<int>(width) || y >= static_cast<int>(height)) {break;}
        if (cells[y * width + x]) {
          points.push_back({range * std::cos(angle), range * std::sin(angle)});
          break;
        }
      }
    }
    return points;
  }
};
}  // namespace

TEST(ScanLocalizer, PoseInverseRoundTrips)
{
  const Pose2 pose{1.2, -3.4, 2.5};
  const auto identity = compose(pose, inverse(pose));
  EXPECT_NEAR(identity.x, 0., 1e-12);
  EXPECT_NEAR(identity.y, 0., 1e-12);
  EXPECT_NEAR(identity.yaw, 0., 1e-12);
}

TEST(ScanLocalizer, DistanceFieldIsEuclidean)
{
  std::vector<bool> cells(20 * 20);
  cells[10 * 20 + 10] = true;
  const DistanceField field(cells, 20, 20, 1., 0., 0.);
  EXPECT_NEAR(field.at(13.5, 14.5).distance, 5., 1e-6);
  EXPECT_GT(field.at(13.5, 10.5).dx, .9);
  EXPECT_EQ(field.at(-50., 0.).dx, 0.);
  EXPECT_THROW(DistanceField(std::vector<bool>(400), 20, 20, 1., 0., 0.), std::invalid_argument);
}

TEST(ScanLocalizer, RemovesAmclErrorAndFollowsOdometry)
{
  const Room room;
  ScanLocalizer localizer(room.field());
  const Pose2 truth{4., 2.5, .4};
  // Odom starts at the robot, so the true map -> odom equals the first pose.
  const Pose2 amcl{truth.x + .25, truth.y - .2, truth.yaw + .06};
  Pose2 odom{};
  for (int step = 0; step < 20; ++step) {
    ASSERT_TRUE(localizer.update(1 + step, odom, amcl, room.scan(compose(truth, odom))));
    odom = compose(odom, {.04, 0., .03});
  }
  const auto result = localizer.correction(20, 0);
  ASSERT_TRUE(result);
  EXPECT_NEAR(result->x, truth.x, .05);
  EXPECT_NEAR(result->y, truth.y, .05);
  EXPECT_NEAR(result->yaw, truth.yaw, .01);
}

TEST(ScanLocalizer, UniformAisleHoldsOdometryAgainstAmclDrift)
{
  const Room aisle(false);
  ScanLocalizer localizer(aisle.field());
  const Pose2 truth{5., 3., 0.};
  for (int step = 0; step < 50; ++step) {
    // AMCL slides 0.5 m along the direction the scan cannot observe.
    const Pose2 amcl{truth.x + .01 * step, truth.y, truth.yaw};
    ASSERT_TRUE(localizer.update(1 + step, {}, amcl, aisle.scan(truth)));
  }
  EXPECT_NEAR(localizer.correction(50, 0)->x, truth.x, .02);
}

TEST(ScanLocalizer, RejectsSparseStaleAndDistantScans)
{
  const Room room;
  ScanLocalizer localizer(room.field());
  EXPECT_FALSE(localizer.correction(0, 100));
  EXPECT_FALSE(localizer.update(1, {}, {}, std::vector<Point2>(5)));
  const Pose2 pose{4., 2.5, 0.};
  ASSERT_TRUE(localizer.update(100, {}, pose, room.scan(pose)));
  EXPECT_FALSE(localizer.update(100, {}, pose, room.scan(pose)));
  EXPECT_TRUE(localizer.correction(150, 50));
  EXPECT_FALSE(localizer.correction(151, 50));
}

TEST(ScanLocalizer, CalibrationSubtractsBoundedOffset)
{
  MapCalibration coefficients{};
  coefficients[0] = .1;     // x offset
  coefficients[6 + 2] = .01;  // y offset grows with y
  const auto pose = calibrate_pose({1., 10., .5}, coefficients);
  EXPECT_NEAR(pose.x, .9, 1e-12);
  EXPECT_NEAR(pose.y, 9.9, 1e-12);
  EXPECT_NEAR(pose.yaw, .5, 1e-12);
  EXPECT_NEAR(calibrate_pose({0., 1000., 0.}, coefficients).y, 999.7, 1e-9);
}
