#include "ur_modern_driver/ros/force_turn.h"
#include <algorithm>
#include <cmath>

namespace force_turn
{
namespace
{
bool bounded(double x, double low, double high)
{
  return std::isfinite(x) && x >= low && x <= high;
}

bool within(const Six& values, double limit)
{
  for (double x : values)
    if (!bounded(x, -limit, limit)) return false;
  return true;
}

bool jointWindow(const Profile& p, const Sample& s, double radius)
{
  for (size_t i = 0; i < 6; ++i)
    if (std::abs(s.q[i] - p.joints[i]) > radius) return false;
  return std::abs(std::sin(s.q[2])) > 0.15 && std::abs(std::sin(s.q[4])) > 0.15;
}

double yaw(const Pose& pose)
{
  return std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
}
}

Pose transform(const Six& tcp)
{
  Pose pose = Pose::Identity();
  pose.translation() = Eigen::Vector3d(tcp[0], tcp[1], tcp[2]);
  Eigen::Vector3d r(tcp[3], tcp[4], tcp[5]);
  if (r.norm() > 1e-12) pose.linear() = Eigen::AngleAxisd(r.norm(), r.normalized()).toRotationMatrix();
  return pose;
}

Six vector(const Pose& pose)
{
  const Eigen::AngleAxisd rotation(pose.linear());
  const Eigen::Vector3d r = rotation.axis() * rotation.angle();
  return {{pose.translation().x(), pose.translation().y(), pose.translation().z(), r.x(), r.y(), r.z()}};
}

// Software ceilings reject malformed profiles. Commission narrower operating limits per fixture.
bool Profile::valid() const
{
  if (action <= 0 || name.empty() || name.size() > 64 || !within(entry, 6.3) ||
      !within(offset, 6.3) || !within(joints, 6.3)) return false;
  if (!validSchedule(schedule)) return false;
  const auto& threshold = schedule.distance_threshold;
  const double timeout = turnDuration(schedule);
  if (std::hypot(threshold[0], threshold[1]) > radial || std::abs(threshold[2]) > axial ||
      std::cos(threshold[3]) * std::cos(threshold[4]) < std::cos(tilt) ||
      !(schedule.force_torques.size() == 1 ? progress == 0 : bounded(progress, 0.0001, 0.1 * speed)))
    return false;
  const double radius = transform(offset).inverse().translation().head<2>().norm();
  for (double q : joints)
    if (std::abs(q) + joint_range >= 2 * M_PI) return false;
  if (std::abs(std::sin(joints[2])) <= 0.15 || std::abs(std::sin(joints[4])) <= 0.15) return false;
  return transform(entry).translation().norm() < 2 && transform(offset).translation().norm() < 0.6 &&
         bounded(radius, 0.01, 0.5) &&
         bounded(speed, 0.01, 0.8) && bounded(linear, 1.1 * radius * speed, 0.25) &&
         bounded(radial, 0.0001, 0.015) && bounded(axial, 0.0001, 0.02) &&
         bounded(tilt, 0.001, 0.1) && bounded(entry_yaw, 0.001, 0.3) &&
         bounded(timeout, 0.5, 8) && bounded(dwell, 0.1, 1) &&
         bounded(travel, 0.01, 1.2) && bounded(ceiling, 0.02, 1.5) &&
         bounded(reserve, 0.3 * speed, 0.4) && bounded(joint_range, 0.05, 1.5) &&
         (release ? bounded(clearance, entry_yaw + 0.01, 1.2) : clearance == 0) &&
         std::max({travel, std::abs(threshold[5]), clearance + (release ? entry_yaw : 0)}) <
             std::min(ceiling - reserve, (timeout - dwell) * speed);
}

bool Sample::healthy() const
{
  if (!normal || !std::isfinite(time) || time <= 0 || !within(q, 6.29) || !within(qd, 2) ||
      !within(tcp, 6.3) || !within(speed, 2) || !within(wrench, 290)) return false;
  for (size_t i = 3; i < 6; ++i)
    if (std::abs(wrench[i]) > 40) return false;
  return true;
}

bool Sample::stationary() const
{
  return within(qd, 0.01) && within(speed, 0.005);
}

namespace
{
bool nearPose(const Six& a, const Six& b, double metres, double radians)
{
  if (!within(a, 6.3) || !within(b, 6.3)) return false;
  const Pose delta = transform(a).inverse() * transform(b);
  return delta.translation().norm() <= metres && Eigen::AngleAxisd(delta.linear()).angle() <= radians;
}

bool zeroTcp(const Six& a)
{
  return nearPose(a, Six{}, 1e-8, 1e-8);
}
}

void TcpTracker::report(double stamp, double receipt, const Six& offset, const Sample& last)
{
  timely_ = stamp > 0 && stamp > stamp_ && std::abs(stamp - last.time) <= 0.04 &&
            (stamp_ == 0 || (stamp - stamp_ <= 0.25 && receipt - receipt_ <= 0.25));
  if (!timely_) invalid_ = true;
  stamp_ = stamp;
  receipt_ = receipt;
  offset_ = offset;
  const bool zero = zeroTcp(offset);
  const bool basket = nearPose(offset, basket_, 1e-5, 1e-4);
  if (target_ ? basket : zero) secondary_new_ = true;
  else if (!switching_ || secondary_new_ || !(target_ ? zero : basket)) invalid_ = true;
}

bool TcpTracker::fresh(double now, const Sample& last) const
{
  return timely_ && now - receipt_ <= 0.25 && last.time - stamp_ <= 0.25 &&
         stamp_ - last.time <= 0.04;
}

bool TcpTracker::nominal(double now, const Sample& last) const
{
  return !switching_ && !target_ && fresh(now, last) && zeroTcp(offset_);
}

void TcpTracker::begin(const Sample& flange, const Six& basket, bool to_basket)
{
  if (to_basket) original_ = offset_;
  basket_ = basket;
  anchor_ = flange;
  target_ = to_basket;
  switching_ = true;
  rt_new_ = secondary_new_ = false;
  ack_ = 0;
}

void TcpTracker::acknowledged(double stamp) { ack_ = std::max(stamp, stamp_); }

bool TcpTracker::confirmed(const Sample& flange) const
{
  return !invalid_ && ack_ > 0 && rt_new_ && secondary_new_ && stamp_ > ack_ &&
         flange.time - std::max(ack_, first_new_) >= 0.08;
}

bool TcpTracker::toFlange(Sample& s, double linear)
{
  if (!s.healthy()) return false;
  const Pose tcp = transform(s.tcp);
  const Pose flange = tcp * transform(basket_).inverse();
  bool changed = target_;
  if (switching_)
  {
    if (!s.stationary()) return false;
    for (size_t i = 0; i < 6; ++i)
      if (std::abs(s.q[i] - anchor_.q[i]) > 0.002) return false;
    const bool nominal_pose = nearPose(s.tcp, anchor_.tcp, 0.0005, 0.002);
    const bool basket_pose = nearPose(vector(flange), anchor_.tcp, 0.0005, 0.002);
    if (nominal_pose == basket_pose) return false;
    changed = basket_pose;
    if (changed == target_)
    {
      if (!rt_new_) first_new_ = s.time;
      rt_new_ = true;
    }
    else if (rt_new_) return false;
  }
  if (changed)
  {
    // Positions, twist and wrench are all expressed in controller base axes.
    const Eigen::Vector3d r = tcp.translation() - flange.translation();
    const Eigen::Map<const Eigen::Vector3d> v(s.speed.data()), omega(s.speed.data() + 3);
    const Eigen::Map<const Eigen::Vector3d> f(s.wrench.data()), torque(s.wrench.data() + 3);
    if ((v - omega.cross(r)).norm() > linear || (torque + r.cross(f)).cwiseAbs().maxCoeff() > 40)
      return false;
    s.tcp = vector(flange);
  }
  return true;
}

bool Monitor::enter(const Profile& p, const Sample& s)
{
  if (!p.valid() || !s.healthy() || !s.playing || !s.stationary() ||
      !jointWindow(p, s, std::min(p.joint_range, 0.35))) return false;
  initial_ = transform(s.tcp) * transform(p.offset);
  const Pose diff = (transform(p.entry) * transform(p.offset)).inverse() * initial_;
  entry_angle_ = yaw(diff);
  if (std::abs(entry_angle_) > p.entry_yaw || diff.linear()(2, 2) < std::cos(p.tilt) ||
      diff.translation().head<2>().norm() > p.radial || std::abs(diff.translation().z()) > p.axial) return false;
  p_ = p;
  peak_ = last_angle_ = 0;
  settled_ = -1;
  last_ = s;
  nextStage();
  return true;
}

void Monitor::nextStage()
{
  count_ = 0;
  stage_start_ = last_angle_;
  settled_ = -1;
}

bool Monitor::progressing() const
{
  if (last_angle_ <= stage_start_ || last_.stationary()) return false;
  // The most recent observation at least as old as each window.
  for (double window : {0.1, 0.04})
  {
    size_t i = count_;
    const size_t oldest = count_ > history_.size() ? count_ - history_.size() : 0;
    while (i > oldest && last_.time - history_[(i-1) % history_.size()].first < window) --i;
    if (i == oldest) return false;
    const auto& previous = history_[(i-1) % history_.size()];
    if (last_angle_ - previous.second < p_.progress * (last_.time - previous.first) / 0.1)
      return false;
  }
  return true;
}

Monitor::Result Monitor::observe(const Sample& s, bool stopping)
{
  const double dt = s.time - last_.time;
  if (!s.healthy() || !jointWindow(p_, s, p_.joint_range) || !bounded(dt, 0.001, 0.04)) return VIOLATION;
  for (size_t i = 0; i < 6; ++i)
    if (std::abs(s.q[i] - last_.q[i]) > 2 * dt + 0.002) return VIOLATION;
  const Pose pivot = transform(s.tcp) * transform(p_.offset);
  const Pose diff = initial_.inverse() * pivot;
  const double sign = p_.schedule.force_torques.front() > 0 ? 1 : -1;
  const double angle = sign * yaw(diff);
  const double direction = sign * yaw((transform(p_.entry) * transform(p_.offset)).inverse() * pivot);
  const double velocity = (angle - last_angle_) / dt;
  const Pose step = transform(last_.tcp).inverse() * transform(s.tcp);
  if (step.translation().norm() > 2 * p_.linear * dt + 0.0005 ||
      Eigen::AngleAxisd(step.linear()).angle() > 1.5 * p_.speed * dt + 0.001 ||
      angle < peak_ - 0.005 || angle >= p_.ceiling - (stopping ? 0 : p_.reserve) ||
      std::abs(velocity) > 1.2 * p_.speed + 0.01 ||
      diff.translation().head<2>().norm() > p_.radial || std::abs(diff.translation().z()) > p_.axial ||
      diff.linear()(2, 2) < std::cos(p_.tilt)) return VIOLATION;
  last_ = s;
  last_angle_ = angle;
  peak_ = std::max(peak_, angle);
  history_[count_++ % history_.size()] = {s.time, angle};
  const auto& r = diff.linear();
  const double delta[] = {diff.translation().x(), diff.translation().y(), diff.translation().z(),
                          std::atan2(r(2,1), r(2,2)), std::atan2(-r(2,0), std::hypot(r(2,1), r(2,2))), yaw(diff)};
  bool reached = true;
  for (size_t i = 0; i < 6; ++i)
  {
    const double target = p_.schedule.distance_threshold[i];
    if ((target > 0 && delta[i] < target) || (target < 0 && delta[i] > target)) reached = false;
  }
  if (!reached || angle < p_.travel || (p_.release && direction < p_.clearance))
  {
    settled_ = -1;
    return MOVING;
  }
  // A stop is only requested after the full dwell. Cleanup independently
  // requires fresh stationary samples as well as the final travel window.
  if (p_.release || stopping) return GOAL;
  if (std::abs(velocity) > 0.005 || !s.stationary()) settled_ = -1;
  else if (settled_ < 0) settled_ = s.time;
  return settled_ >= 0 && s.time - settled_ >= p_.dwell ? GOAL : MOVING;
}
}  // namespace force_turn
