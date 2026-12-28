// Copyright 2026 Alexandros Filotheou
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include <cstddef>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

#include "chord_localisation/odometry.hpp"
#include "chord_localisation/geometry.hpp"

namespace chord_localisation::test
{
namespace
{

/** @brief What rounding may add to a length of a few metres. */
constexpr double rounding_m = 1e-9;
/** @brief What rounding may add to an angle of a few turns. */
constexpr double rounding_rad = 1e-12;

/** @brief The time from one scan to the next, in seconds. */
constexpr double scan_period_s = 0.1;

/** @brief One keyframe at a time, a start from the wheels and no limit on the
 * motion. */
constexpr OdometrySettings wheel_settings{
  .keyframe_distance_m = 0.5,
  .keyframe_angle_rad = 0.1,
  .keyframe_count = 1,
  .start_from_wheel_odometry = true,
  .max_speed_m_s = 0.0,
  .max_turn_rate_rad_s = 0.0};

/** @brief Returns a scan whose only range is its number, by which a matcher
 * can tell the scans apart. */
std::vector<double> numberedScan(std::size_t number)
{
  return {static_cast<double>(number)};
}

/** @brief Runs the odometry over one numbered scan for each pose of the wheel
 * odometry and returns what it gives for the last one. */
std::optional<Pose> lastPose(Odometry& odometry,
  const std::vector<Pose>& wheel_poses)
{
  std::optional<Pose> pose;
  for (std::size_t i = 0; i < wheel_poses.size(); ++i)
  {
    pose = odometry.process({
      .stamp_s = scan_period_s * static_cast<double>(i),
      .ranges = numberedScan(i),
      .wheel_pose = wheel_poses[i]});
  }
  return pose;
}

/**
 * @brief After a scan with no match, the next match starts from the motion of
 * the wheels since the last scan that had one. The matcher returns its start,
 * so the expected pose is that of the wheel odometry.
 */
TEST(Odometry, StartsFromWheelMotionSinceLastAnsweredScan)
{
  const std::vector<Pose> wheel_poses{{0.0, 0.0, 0.0}, {0.1, 0.0, 0.02},
    {0.2, 0.01, 0.04}, {0.3, 0.02, 0.05}};
  const std::vector<double> refused_scan = numberedScan(2);
  Odometry odometry(wheel_settings,
    [&](const std::vector<double>& scan, const std::vector<Keyframe>&,
      const Pose& start)
    {
      return scan == refused_scan ? std::nullopt : std::optional<Pose>(start);
    });

  const std::optional<Pose> pose = lastPose(odometry, wheel_poses);

  ASSERT_TRUE(pose);
  EXPECT_NEAR(pose->x, wheel_poses.back().x, rounding_m);
  EXPECT_NEAR(pose->y, wheel_poses.back().y, rounding_m);
  EXPECT_NEAR(pose->heading, wheel_poses.back().heading, rounding_rad);
}

}  // namespace
}  // namespace chord_localisation::test
