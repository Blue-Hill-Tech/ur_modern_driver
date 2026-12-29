#include "ur_modern_driver/ros/force_session.h"
#include "force_fixture.h"
#include "ur_modern_driver/ur/state_parser.h"
#include <gtest/gtest.h>

namespace force_turn
{
TEST(ForceProfile, SecondaryTcpOffsetUsesControllerTimeAndSecondPose)
{
  URStateParser_V3_5 parser;
  Six observed{};
  double stamp = 0;
  parser.tcp_offset = [&](double t, const Six& v) { stamp = t; observed = v; };
  const size_t mode = 5 + RobotModeData_V3_5::SIZE;
  const size_t length = 5 + mode + 5 + 12 * sizeof(double);
  std::vector<uint8_t> b(length);
  b[3] = length;
  b[4] = 16;
  b[8] = mode;
  b[15] = 0x0f;
  b[16] = 0x42;
  b[17] = 0x40;  // 1,000,000 us
  b[5 + mode + 3] = 101;
  b[5 + mode + 4] = 4;
  b[length - 48] = 0x3f;
  b[length - 47] = 0xe0;
  std::vector<std::unique_ptr<StatePacket>> results;
  BinParser input(b.data(), b.size());
  ASSERT_TRUE(parser.parse(input, results));
  EXPECT_DOUBLE_EQ(1, stamp);
  EXPECT_DOUBLE_EQ(0.5, observed[0]);
  b[5 + mode + 3] = 53;
  b[3] -= 48;
  BinParser truncated(b.data(), b.size() - 48);
  ASSERT_TRUE(parser.parse(truncated, results));
  EXPECT_EQ(0, stamp);
}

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
  v["stages"][0][0] = p.schedule.force_torques[0];
  v["stages"][0][1] = p.schedule.force_durations[0];
  for (int i = 0; i < 6; ++i)
  {
    v["compliance"][i] = bool(p.schedule.force_compliance[i]);
    v["thresholds"][i] = 0.;
  }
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
  v["progress"] = p.progress;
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
