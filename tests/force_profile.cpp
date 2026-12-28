#include "ur_modern_driver/ros/force_session.h"
#include "force_fixture.h"
#include <gtest/gtest.h>

namespace force_turn
{
TEST(ForceProfile, StrictLocalParameters)
{
  const auto p = fixture();
  XmlRpc::XmlRpcValue v;
  v["name"] = p.name;
  v["action"] = p.action;
  v["mode"] = "seat";
  for (int i = 0; i < 6; ++i)
  {
    v["entry"][i] = p.entry[i];
    v["joints"][i] = p.joints[i];
    v["offset"][i] = p.offset[i];
  }
  v["torque"] = p.torque;
  v["entry_yaw"] = p.entry_yaw;
  v["travel"] = p.travel;
  v["clearance"] = p.clearance;
  v["ceiling"] = p.ceiling;
  v["speed"] = p.speed;
  v["linear"] = p.linear;
  v["radial"] = p.radial;
  v["axial"] = p.axial;
  v["tilt"] = p.tilt;
  v["dwell"] = p.dwell;
  v["timeout"] = p.timeout;
  v["reserve"] = p.reserve;
  EXPECT_THROW(parseProfile(v), std::invalid_argument);
  v["joint_range"] = p.joint_range;
  EXPECT_TRUE(parseProfile(v).valid());
  auto bad = v;
  bad["offset"][6] = 0;
  EXPECT_THROW(parseProfile(bad), std::invalid_argument);
  bad = v;
  bad["travel"] = "0.1";
  EXPECT_THROW(parseProfile(bad), std::invalid_argument);
  v["raw"] = true;
  EXPECT_THROW(parseProfile(v), std::invalid_argument);
}
}
