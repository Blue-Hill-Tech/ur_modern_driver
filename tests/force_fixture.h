#pragma once
#include "ur_modern_driver/ros/force_turn.h"

namespace force_turn
{
// Synthetic geometry and samples only. No controller connection.
inline Profile fixture()
{
  Profile p;
  p.name = "synthetic";
  p.action = 123;
  p.offset[0] = 0.1;
  p.joints[2] = p.joints[4] = 1;
  p.torque = 1;
  p.entry_yaw = 0.1;
  p.travel = 0.02;
  p.ceiling = 0.5;
  p.speed = 0.4;
  p.linear = 0.05;
  p.radial = p.axial = 0.002;
  p.tilt = 0.03;
  p.dwell = 0.1;
  p.timeout = 3;
  p.reserve = 0.15;
  p.joint_range = 1;
  return p;
}

inline Sample point(const Profile& p, double t, double angle = 0)
{
  Sample s;
  s.time = s.receipt = t;
  s.q = p.joints;
  s.q[5] += angle;
  s.normal = s.playing = true;
  Pose pivot = transform(p.entry) * transform(p.offset);
  pivot.rotate(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
  s.tcp = vector(pivot * transform(p.offset).inverse());
  return s;
}
}
