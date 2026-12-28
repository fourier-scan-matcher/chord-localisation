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

#include "chord_localisation/odometry.hpp"

#include <cmath>
#include <utility>

namespace chord_localisation
{

namespace
{

/** @brief Below this turn an arc counts as a straight line, in radians. */
constexpr double straight_rad = 1e-9;

/** @brief Where an arc of unit length ends that turns by an angle: along the
 * first heading and to the left of it. */
struct ArcEnd
{
  double along;
  double left;
};

ArcEnd arcEnd(double turn)
{
  if (std::abs(turn) < straight_rad)
  {
    return {1.0, 0.0};
  }
  return {std::sin(turn) / turn, (1.0 - std::cos(turn)) / turn};
}

/** @brief Returns the motion that keeps the speed and the turning rate of
 * another for `ratio` times as long. */
Pose scaledMotion(const Pose& motion, double ratio)
{
  const ArcEnd arc = arcEnd(motion.heading);
  const double square = arc.along * arc.along + arc.left * arc.left;
  const double length_x =
    (arc.along * motion.x + arc.left * motion.y) / square;
  const double length_y =
    (arc.along * motion.y - arc.left * motion.x) / square;

  const double turn = ratio * motion.heading;
  const ArcEnd scaled = arcEnd(turn);
  return {
    ratio * (scaled.along * length_x - scaled.left * length_y),
    ratio * (scaled.left * length_x + scaled.along * length_y),
    turn};
}

}  // namespace

Pose compose(const Pose& pose, const Pose& motion)
{
  const double cosine = std::cos(pose.heading);
  const double sine = std::sin(pose.heading);
  return {
    pose.x + cosine * motion.x - sine * motion.y,
    pose.y + sine * motion.x + cosine * motion.y,
    wrapAngle(pose.heading + motion.heading)};
}

Pose between(const Pose& from, const Pose& to)
{
  const double cosine = std::cos(from.heading);
  const double sine = std::sin(from.heading);
  const double x = to.x - from.x;
  const double y = to.y - from.y;
  return {
    cosine * x + sine * y,
    cosine * y - sine * x,
    wrapAngle(to.heading - from.heading)};
}

Odometry::Odometry(const OdometrySettings& settings, KeyframeMatch match)
: settings_(settings), match_(std::move(match))
{
}

std::optional<Pose> Odometry::process(const StampedScan& scan)
{
  if (keyframes_.empty())
  {
    addKeyframe(scan.ranges, {});
    last_stamp_s_ = scan.stamp_s;
    last_wheel_pose_ = scan.wheel_pose;
    return std::nullopt;
  }

  const std::optional<Pose> matched =
    match_(scan.ranges, keyframesFromNewest(), startOf(scan));
  if (!matched)
  {
    return std::nullopt;
  }

  const Pose pose = compose(keyframes_.front().pose, *matched);
  const Pose motion = between(last_pose_, pose);
  const double elapsed_s = scan.stamp_s - last_stamp_s_;
  if (!isPlausible(motion, elapsed_s))
  {
    return std::nullopt;
  }

  last_pose_ = pose;
  last_motion_ = motion;
  last_duration_s_ = elapsed_s;
  last_stamp_s_ = scan.stamp_s;
  last_wheel_pose_ = scan.wheel_pose;

  if (std::hypot(matched->x, matched->y) >= settings_.keyframe_distance_m ||
    std::abs(wrapAngle(matched->heading)) >= settings_.keyframe_angle_rad)
  {
    addKeyframe(scan.ranges, pose);
  }
  return pose;
}

void Odometry::addKeyframe(const std::vector<double>& scan, const Pose& pose)
{
  keyframes_.insert(keyframes_.begin(), {scan, pose});
  if (keyframes_.size() > settings_.keyframe_count)
  {
    keyframes_.pop_back();
  }
}

std::vector<Keyframe> Odometry::keyframesFromNewest() const
{
  std::vector<Keyframe> keyframes = keyframes_;
  for (Keyframe& keyframe : keyframes)
  {
    keyframe.pose = between(keyframes_.front().pose, keyframe.pose);
  }
  return keyframes;
}

Pose Odometry::startOf(const StampedScan& scan) const
{
  const Pose last = between(keyframes_.front().pose, last_pose_);
  if (settings_.start_from_wheel_odometry && last_wheel_pose_ &&
    scan.wheel_pose)
  {
    return compose(last, between(*last_wheel_pose_, *scan.wheel_pose));
  }
  if (last_duration_s_ <= 0.0)
  {
    return last;
  }
  return compose(last, scaledMotion(last_motion_,
    (scan.stamp_s - last_stamp_s_) / last_duration_s_));
}

bool Odometry::isPlausible(const Pose& motion, double elapsed_s) const
{
  const bool is_too_fast = settings_.max_speed_m_s > 0.0 &&
    std::hypot(motion.x, motion.y) > settings_.max_speed_m_s * elapsed_s;
  const bool turns_too_fast = settings_.max_turn_rate_rad_s > 0.0 &&
    std::abs(motion.heading) > settings_.max_turn_rate_rad_s * elapsed_s;
  return !is_too_fast && !turns_too_fast;
}

}  // namespace chord_localisation
