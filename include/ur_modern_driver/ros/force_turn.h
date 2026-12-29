#pragma once

#include <array>
#include <string>
#include <Eigen/Geometry>

namespace force_turn
{
using Six = std::array<double, 6>;
using Pose = Eigen::Isometry3d;

struct Profile
{
  int action = 0;
  std::string name;
  bool release = false;
  Six entry{}, offset{}, joints{};
  double torque = 0, entry_yaw = 0, travel = 0, clearance = 0, ceiling = 0;
  double speed = 0, linear = 0, radial = 0, axial = 0, tilt = 0;
  double dwell = 0, timeout = 0, reserve = 0, joint_range = 0;
  bool valid() const;
};

struct Sample
{
  double time = 0, receipt = 0;
  Six tcp{}, q{}, qd{}, wrench{}, speed{};
  bool normal = false, playing = false, stopped = false;
  bool healthy() const;
  bool stationary() const;
};

Pose transform(const Six& tcp);
Six vector(const Pose& pose);

// The two streams are asynchronous. Only RT observations select the frame
// for an individual sample. Secondary offset reports independently confirm it.
class TcpTracker
{
public:
  void report(double stamp, double receipt, const Six& offset, const Sample& last);
  bool fresh(double now, const Sample& last) const;
  bool nominal(double now, const Sample& last) const;
  void begin(const Sample& flange, const Six& basket, bool to_basket);
  void acknowledged(double stamp);
  bool confirmed(const Sample& flange) const;
  void finish() { switching_ = false; }
  bool toFlange(Sample& s, double linear);
  const Six& original() const { return original_; }
  bool invalid() const { return invalid_; }
  void reset() { invalid_ = false; }

private:
  Six original_{}, basket_{}, offset_{};
  Sample anchor_;
  double stamp_ = 0, receipt_ = 0, ack_ = 0, first_new_ = 0;
  bool switching_ = false, target_ = false, rt_new_ = false, secondary_new_ = false;
  bool invalid_ = false, timely_ = false;
};

class Monitor
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  bool enter(const Profile& profile, const Sample& sample);
  const Pose& frame() const { return initial_; }
  enum Result { MOVING, GOAL, VIOLATION };
  Result observe(const Sample& sample, bool stopping);

private:
  Profile p_;
  Pose initial_ = Pose::Identity();
  double entry_angle_ = 0, peak_ = 0, settled_ = -1, last_angle_ = 0;
  Sample last_;
};
}  // namespace force_turn
