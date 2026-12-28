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

#ifndef CHORD_LOCALISATION_ODOMETRY_HPP
#define CHORD_LOCALISATION_ODOMETRY_HPP

#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

#include "chord_localisation/geometry.hpp"

namespace chord_localisation
{

/** @brief Returns the pose that `motion` leads to when it starts at `pose`. */
Pose compose(const Pose& pose, const Pose& motion);

/** @brief Returns the motion that leads from one pose to another. */
Pose between(const Pose& from, const Pose& to);

/** @brief The settings of the keyframe odometry. */
struct OdometrySettings
{
  /** @brief A scan becomes the keyframe when its match lies this far from
   * the keyframe, in metres, or is turned by this angle, in radians. */
  double keyframe_distance_m{0.0};
  double keyframe_angle_rad{0.0};
  /** @brief The most keyframes that a scan is matched against at once. It is
   * at least 1. */
  std::size_t keyframe_count{1};
  /** @brief Starts a match from the motion of the wheel odometry since the
   * last scan that was not refused. Without one, it starts from the previous
   * motion. */
  bool start_from_wheel_odometry{false};
  /** @brief The fastest motion that a match may have. 0 sets no limit. */
  double max_speed_m_s{0.0};
  double max_turn_rate_rad_s{0.0};
};

/** @brief One scan with its time. */
struct StampedScan
{
  double stamp_s;
  /** @brief The ranges of a whole turn, as the matcher takes them. */
  std::vector<double> ranges;
  /** @brief The pose of the sensor at the scan, by the wheel odometry. */
  std::optional<Pose> wheel_pose;
};

/** @brief A scan that others are matched against. */
struct Keyframe
{
  std::vector<double> scan;
  Pose pose;
};

/**
 * @brief Matches a scan against the last keyframes and returns its pose in the
 * frame of the newest one. The arguments are the scan, the keyframes from the
 * newest to the oldest, in the frame of the newest, and the pose at which the
 * match starts. It returns nothing when the match has no result.
 */
using KeyframeMatch = std::function<std::optional<Pose>(
  const std::vector<double>&, const std::vector<Keyframe>&, const Pose&)>;

/**
 * @brief Keyframe odometry with any matcher.
 *
 * Each match starts from the last pose, moved by the motion since the last scan
 * that was not refused. This motion comes from the wheel odometry when the
 * setting `start_from_wheel_odometry` asks for it and both scans have a wheel
 * pose. Otherwise it is the previous motion, continued at the same speed and
 * turning rate for the time between the two scans. A match with neither motion
 * starts from the last pose itself.
 */
class Odometry
{
  public:

  Odometry(const OdometrySettings& settings, KeyframeMatch match);

  /**
   * @brief Takes the next scan and returns the pose of the sensor in the
   * frame of the first scan.
   *
   * It returns nothing for the first scan, for a match with no result, and for
   * a match that moves faster than the limits. After such a match the next
   * scan is matched as if this one had not come.
   */
  std::optional<Pose> process(const StampedScan& scan);

  private:

  /** @brief Makes a scan the newest keyframe, and forgets the oldest one when
   * there are too many. */
  void addKeyframe(const std::vector<double>& scan, const Pose& pose);

  /** @brief Returns the keyframes in the frame of the newest one. */
  std::vector<Keyframe> keyframesFromNewest() const;

  /** @brief Returns the pose at which the match of a scan starts, in the frame
   * of the newest keyframe. */
  Pose startOf(const StampedScan& scan) const;

  /** @brief Returns whether the sensor can make a motion in a time. */
  bool isPlausible(const Pose& motion, double elapsed_s) const;

  OdometrySettings settings_;
  KeyframeMatch match_;
  /** @brief The keyframes from the newest to the oldest, in the frame of the
   * first scan. */
  std::vector<Keyframe> keyframes_;
  Pose last_pose_{};
  double last_stamp_s_{};
  std::optional<Pose> last_wheel_pose_;
  Pose last_motion_{};
  double last_duration_s_{};
};

}  // namespace chord_localisation

#endif  // CHORD_LOCALISATION_ODOMETRY_HPP
