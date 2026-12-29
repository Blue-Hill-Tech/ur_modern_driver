#include "force_fixture.h"
#include <gtest/gtest.h>

namespace force_turn
{
TEST(ForceSchedule, EnforcesEverySignedThresholdAndProfileLimit)
{
  auto p = fixture();
  p.schedule.distance_threshold = {{-0.0002,0,0,0,0,0.025}};
  ASSERT_TRUE(p.valid());
  Monitor m;
  ASSERT_TRUE(m.enter(p, point(p, 1)));
  for (int i = 1; i <= 15; ++i)
    ASSERT_EQ(Monitor::MOVING, m.observe(point(p, 1 + i*0.008, i*0.002), false));
  auto s = point(p, 1.128, 0.03);
  EXPECT_EQ(Monitor::MOVING, m.observe(s, true));
  s.tcp[0] -= 0.0003;
  s.time += 0.008;
  EXPECT_EQ(Monitor::GOAL, m.observe(s, true));
  s.tcp[0] += 0.0003;
  s.time += 0.008;
  EXPECT_EQ(Monitor::MOVING, m.observe(s, true));
  p.schedule.distance_threshold[3] = 0.01;
  EXPECT_FALSE(p.valid());
  p.schedule.force_compliance[3] = 1;
  EXPECT_TRUE(p.valid());
  p.schedule.distance_threshold[5] = -0.01;
  EXPECT_FALSE(p.valid());
  p.schedule.distance_threshold[5] = 0.4;
  EXPECT_FALSE(p.valid());
}

TEST(ForceSchedule, RejectsMalformedStages)
{
  auto p = fixture();
  p.schedule.force_torques = {1, 2};
  p.schedule.force_durations = {0.4, 1.2};
  EXPECT_FALSE(p.valid());
  p.progress = 0.003;
  EXPECT_TRUE(p.valid());
  for (double t : {0., -1., 11., double(NAN)})
  {
    p.schedule.force_torques[1] = t;
    EXPECT_FALSE(p.valid());
  }
  p.schedule.force_torques[1] = 2;
  for (double t : {0.299, 7.7, double(NAN)})
  {
    p.schedule.force_durations[1] = t;
    EXPECT_FALSE(p.valid());
  }
}

TEST(ForceTurn, ProfileBounds)
{
  Profile p = fixture();
  ASSERT_TRUE(p.valid());
  for (double bad : {0., -0.1, 20., std::nan(""), HUGE_VAL})
  {
    p = fixture(); p.speed = bad; EXPECT_FALSE(p.valid());
    p = fixture(); p.reserve = bad; EXPECT_FALSE(p.valid());
    p = fixture(); p.schedule.force_durations[0] = bad; EXPECT_FALSE(p.valid());
  }
  p = fixture(); p.joints[2] = 0; EXPECT_FALSE(p.valid());
  p = fixture(); p.offset[0] = 0; EXPECT_FALSE(p.valid());
  p = fixture(); p.schedule.force_torques[0] = 0; EXPECT_FALSE(p.valid());
  p = fixture(); p.linear = 0.01; EXPECT_FALSE(p.valid());
  p = fixture(); p.travel = p.ceiling - p.reserve; EXPECT_FALSE(p.valid());
  p = fixture(); p.release = true; EXPECT_FALSE(p.valid());
}

TEST(ForceTurn, EntryAndFeedback)
{
  Monitor m;
  Profile p = fixture();
  auto s = point(p, 1);
  s.q[4] = 0;
  EXPECT_FALSE(m.enter(p, s));
  EXPECT_FALSE(m.enter(p, point(p, 1, 0.2)));
  s = point(p, 1);
  s.tcp[1] = 0.003;
  EXPECT_FALSE(m.enter(p, s));
  auto rejects = [&](Sample bad) {
    ASSERT_TRUE(m.enter(p, point(p, 1)));
    EXPECT_EQ(Monitor::VIOLATION, m.observe(bad, false));
  };
  rejects(point(p, 1));
  rejects(point(p, 1.05));
  rejects(point(p, 1.01, 0.01));
  s = point(p, 1.01); s.wrench[3] = 50; rejects(s);
  s = point(p, 1.01); s.q[0] = 0.1; rejects(s);
  s = point(p, 1.01); s.tcp[0] = NAN; rejects(s);
  s = point(p, 1.01); s.tcp[1] = 0.003; rejects(s);
  s = point(p, 1.01); s.tcp[2] = 0.003; rejects(s);
  s = point(p, 1.01); s.tcp[3] = 0.04; rejects(s);
}

TEST(ForceTurn, SeatNeedsTravelThenContinuousDwell)
{
  Monitor m;
  Profile p = fixture();
  p.entry[3] = 1.5;
  p.offset[4] = 0.4;
  ASSERT_TRUE(m.enter(p, point(p, 1)));
  for (int i = 1; i <= 50; ++i)
    ASSERT_EQ(Monitor::MOVING, m.observe(point(p, 1 + i * 0.01, std::min(0.03, std::max(0., (i - 30) * 0.002))), false));
  Sample s = point(p, 1.51, 0.03); s.qd[0] = 0.05;
  EXPECT_EQ(Monitor::MOVING, m.observe(s, false));
  for (int i = 52; i <= 61; ++i)
    ASSERT_EQ(Monitor::MOVING, m.observe(point(p, 1 + i * 0.01, 0.03), false));
  EXPECT_EQ(Monitor::GOAL, m.observe(point(p, 1.63, 0.03), false));
}

TEST(ForceTurn, ReleaseUsesAbsoluteClearance)
{
  Monitor m;
  Profile p = fixture();
  p.release = true;
  p.clearance = 0.15;
  p.schedule.force_torques[0] = -1;
  ASSERT_TRUE(m.enter(p, point(p, 1, 0.04)));
  for (int i = 1; i < 95; ++i)
    ASSERT_EQ(Monitor::MOVING, m.observe(point(p, 1 + i * 0.01, 0.04 - i * 0.002), false));
  EXPECT_EQ(Monitor::GOAL, m.observe(point(p, 1.96, -0.152), false));
  EXPECT_EQ(Monitor::VIOLATION, m.observe(point(p, 1.98, -0.146), true));
}

TEST(ForceTurn, TravelReserveAndHardCeiling)
{
  Monitor m;
  Profile p = fixture();
  for (bool stopping : {false, true})
  {
    ASSERT_TRUE(m.enter(p, point(p, 1)));
    const int limit = stopping ? 250 : 175;
    for (int i = 1; i < limit; ++i)
      ASSERT_NE(Monitor::VIOLATION, m.observe(point(p, 1 + i * 0.01, i * 0.002), stopping));
    EXPECT_EQ(Monitor::VIOLATION, m.observe(point(p, 1 + limit * 0.01, limit * 0.002 + 0.001), stopping));
  }
}
}
