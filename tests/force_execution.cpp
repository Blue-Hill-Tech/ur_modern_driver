#include "force_fixture.h"
#include "ur_modern_driver/ros/force_execution.h"
#include <gtest/gtest.h>
#include <boost/make_shared.hpp>

namespace force_turn
{
namespace
{
class Sim : public Execution
{
public:
  explicit Sim(const std::string& dir) : Execution(dir)
  {
    robot_ = 1;
    profiles_[123] = fixture();
    payload_ = {{1, 0, 0, 0.09}};
    cmd.payload = payload_;
    cmd.tcp_offset[0] = 0.1;
    cmd.robot_id = 1;
    cmd.action_id = 123;
    cmd.profile = "synthetic";
    copySchedule(cmd, fixture().schedule);
    cmd.session = "test";
    cmd.state = Message::PREPARE;
    state(true);
    feedback(point(fixture(), t));
    offsetFeedback(t, Six{});
  }
  Message last, cmd;
  std::string fault;
  double t = 1;
  int starts = 0, stops = 0, resets = 0, kicks = 0, emergency = 0;
  bool active = true, script = true;
  double now() const override { return t; }
  bool alive() const override { return true; }
  void publish(const Message& msg) override { last = msg; }
  bool reserve() override { return gate().reserved = fault != "busy"; }
  int settles = 0;
  bool settle() override
  {
    ++settles;
    if (fault == "settle_throw") throw std::runtime_error("test");
    return fault != "settle";
  }
  bool arm() override { return fault != "watchdog"; }
  int loads = 0, switches = 0, packets = 0, restart_delay = 0;
  Six tcp{};
  bool setLoad() override
  {
    EXPECT_EQ(loads, switches);
    ++loads;
    if (fault == "slow_load") t += 0.11;
    return fault != "load";
  }
  bool setTcp(const Six& offset) override
  {
    ++switches;
    EXPECT_EQ(loads, switches);
    EXPECT_EQ(switches == 1 ? fixture().offset : Six{}, offset);
    if (fault == "late" || (fault == "late_reset" && switches == 2)) t += 0.11;
    if (fault != "nochange") tcp = offset;
    return fault != "write" && !(fault == "reset" && switches == 2);
  }
  bool startForce(const Six& frame, const Profile&) override
  {
    EXPECT_EQ(fixture().offset, frame);
    EXPECT_EQ(1, switches);
    ++starts;
    if (fault == "throw") throw std::runtime_error("start");
    return fault != "start";
  }
  int updates = 0;
  void staged()
  {
    auto& p = profiles_.at(123);
    p.schedule.force_torques = {1, 2};
    p.schedule.force_durations = {0.32, 1};
    p.progress = 0.002;
    copySchedule(cmd, p.schedule);
  }
  bool updateForce(double torque) override
  {
    EXPECT_EQ(2, torque);
    ++updates;
    if (fault == "late_update") t += 0.06;
    return fault != "update";
  }
  bool kick() override { ++kicks; return fault != "kick"; }
  bool stopForce() override { ++stops; return fault != "stop"; }
  void stopScript() override { script = false; }
  bool stopped() override { return !script && fault != "verify"; }
  bool restore() override
  {
    ++resets;
    if (fault == "slow" || fault == "hung")
    {
      for (int i = 0; i < (fault == "slow" ? 150 : 350); ++i)
      {
        t += 0.008;
        auto s = point(fixture(), t, 0.03);
        s.playing = false;
        s.stopped = true;
        feedback(s);
        if (i % 12 == 0) offsetFeedback(t, tcp);
      }
    }
    if (fault == "delayed" || fault == "preplay_only")
    {
      restart_delay = 18;
      return true;
    }
    return script = fault != "restore";
  }
  bool playing() override { return script; }
  void scriptActive(bool enabled) override { active = enabled; }
  void emergencyStop() override { ++emergency; }

  void send() { request(boost::make_shared<Message>(cmd)); }
  void step(double angle = 0, bool consent = true)
  {
    t += 0.008;
    Sample sample = point(fixture(), t, angle);
    if (restart_delay && --restart_delay == 0) script = true;
    if (starts && !stops && !updates && fault != "stall" && cmd.force_torques.size() > 1 && angle < 0.03)
      sample.qd[5] = 0.08;
    sample.playing = script;
    sample.stopped = !script;
    sample.tcp = vector(transform(sample.tcp) * transform(tcp));
    if (fault == "drift" && switches) sample.q[3] = 0.01;
    if (fault == "flange" && starts) sample.speed[5] = 0.7;
    if (fault == "wrench" && starts) { sample.wrench[1] = 200; sample.wrench[5] = 30; }
    feedback(sample);
    if (++packets % 12 == 0 && fault != "missing" &&
        !(fault == "preplay_only" && resets && script))
    {
      Six report = tcp;
      if (fault == "wrong" && switches == 1) report[1] = 0.01;
      if (fault == "post" && resets) report = fixture().offset;
      offsetFeedback(fault == "stale" ? t - 0.3 : t, report);
    }
    if (consent)
    {
      cmd.state = Message::CONSENT;
      cmd.challenge = last.challenge;
      send();
    }
    tick();
  }
  void run()
  {
    send();
    for (int i = 1; i < 180 && last.state != Message::FAILED && last.state != Message::SUCCESS; ++i)
      step(std::min(0.03, std::max(0., (i - 34) * 0.002)));
  }
};

class ForceExecution : public ::testing::Test
{
protected:
  char dir[64] = "/tmp/force-test-XXXXXX";
  void SetUp() override { ASSERT_NE(nullptr, mkdtemp(dir)); }
  void TearDown() override
  {
    Marker mark("driver", dir);
    if (mark.blocked()) { EXPECT_TRUE(mark.clear()); }
    EXPECT_EQ(0, rmdir(dir));
    gate().reserved = false;
  }
};

TEST(ForceInterlock, CanStopOtherOutputsWithoutReleasingTool)
{
  Interlock lock;
  lock.hold_outputs = {1, 16};
  EXPECT_TRUE(lock.allowDigital(1, 1));
  lock.reserved = true;
  EXPECT_FALSE(lock.allowDigital(1, 0));
  EXPECT_FALSE(lock.allowDigital(16, 1));
  EXPECT_FALSE(lock.allowDigital(5, 1));
  EXPECT_FALSE(lock.allowDigital(18, 0));
  EXPECT_TRUE(lock.allowDigital(5, 0));
}

TEST_F(ForceExecution, RetainedMarkerAlsoBlocksDisabledRestartAndToolWrites)
{
  for (const std::string owner : {"pilot", "application", "driver"})
  {
    Marker marker(owner, dir);
    ASSERT_FALSE(restartBlocked(dir));
    ASSERT_TRUE(marker.claim());
    EXPECT_TRUE(restartBlocked(dir));
    Interlock commands;
    EXPECT_FALSE(commands.allowToolChange(dir));
    commands.enabled = true;
    EXPECT_FALSE(commands.allowToolChange(dir));
    EXPECT_FALSE(commands.tool_changed);
    EXPECT_TRUE(marker.clear());
    EXPECT_TRUE(commands.allowToolChange(dir));
    EXPECT_TRUE(commands.tool_changed);
  }
}

TEST_F(ForceExecution, AdmissionProbesWithoutMotionAndRejectsChangedTool)
{
  Sim sim(dir);
  sim.cmd.state = Message::CHECK;
  sim.send();
  EXPECT_EQ(Message::CLEAR, sim.last.state);
  EXPECT_EQ(sim.cmd.session, sim.last.session);
  EXPECT_FALSE(gate().reserved);
  sim.last = Message();
  gate().tool_changed = true;
  sim.send();
  EXPECT_NE(Message::CLEAR, sim.last.state);
  sim.cmd.state = Message::PREPARE;
  sim.send();
  EXPECT_FALSE(gate().reserved);
  EXPECT_EQ(0, sim.settles);
  EXPECT_EQ(0, sim.starts);
  gate().tool_changed = false;
}

TEST_F(ForceExecution, ReservationConsentAndCleanHandoff)
{
  Sim sim(dir);
  sim.run();
  ASSERT_EQ(Message::SUCCESS, sim.last.state);
  EXPECT_EQ(1, sim.starts);
  EXPECT_EQ(1, sim.stops);
  EXPECT_GT(sim.kicks, 0);
  EXPECT_EQ(2, sim.switches);
  EXPECT_EQ(Six{}, sim.tcp);
  EXPECT_EQ(1, sim.resets);
  EXPECT_TRUE(sim.active);
  EXPECT_FALSE(gate().reserved);
  EXPECT_FALSE(Marker("driver", dir).blocked());
  EXPECT_FALSE(sim.allowTrajectory(fixture().joints));
  EXPECT_TRUE(sim.allowTrajectory(point(fixture(), 1, 0.03).q));
}

TEST_F(ForceExecution, RetryReservationAndAllowSlowRestoreAfterConfirmedStop)
{
  Sim sim(dir);
  sim.fault = "busy";
  sim.send();
  EXPECT_FALSE(Marker("driver", dir).blocked());
  sim.fault = "slow";
  sim.run();
  EXPECT_EQ(Message::SUCCESS, sim.last.state);
  EXPECT_EQ(1, sim.starts);
  EXPECT_EQ(1, sim.resets);
  sim.cmd.state = Message::PREPARE;
  sim.send();
  EXPECT_FALSE(gate().reserved);
}

TEST_F(ForceExecution, RequireOffsetAfterRestoredScriptActuallyPlays)
{
  Sim delayed(dir);
  delayed.fault = "delayed";
  delayed.run();
  ASSERT_EQ(Message::SUCCESS, delayed.last.state);
  Sim missing(dir);
  missing.fault = "preplay_only";
  missing.run();
  EXPECT_EQ(1, missing.resets);
  EXPECT_EQ(Message::FAILED, missing.last.state);
  EXPECT_TRUE(Marker("driver", dir).blocked());
  EXPECT_TRUE(gate().reserved);
}

TEST_F(ForceExecution, PilotCancellationStopsOrdinaryServoAndCannotRearm)
{
  for (auto fault : {"", "settle", "settle_throw"})
  {
    Sim sim(dir);
    sim.fault = fault;
    sim.stopPilotTrajectory();
    sim.send();
    EXPECT_EQ(1, sim.settles);
    EXPECT_EQ(sim.fault.empty() ? 0 : 1, sim.emergency);
    EXPECT_EQ(0, sim.starts);
    EXPECT_FALSE(gate().reserved);
  }
}

TEST_F(ForceExecution, StageBoundariesRequireProgressAndTimelyUpdate)
{
  for (const std::string fault : {"", "stall", "update", "late_update", "windup", "dwell"})
  {
    Sim sim(dir);
    sim.fault = fault;
    sim.staged();
    sim.send();
    int n = 0;
    for (int i = 0; i < 220 && sim.last.state != Message::FAILED && sim.last.state != Message::SUCCESS; ++i)
    {
      if (sim.starts) ++n;
      const double angle = fault == "stall" ? 0 : fault == "windup" ? std::min(0.009, n * 0.0006) :
                           std::min(0.03, n * (fault == "dwell" ? 0.0009 : 0.0006));
      sim.step(angle);
    }
    EXPECT_EQ(1, sim.starts) << fault;
    EXPECT_EQ(1, sim.stops) << fault;
    EXPECT_EQ(fault.empty() || fault == "dwell" ? Message::SUCCESS : Message::FAILED, sim.last.state) << fault;
    EXPECT_EQ(fault.empty() || fault == "update" || fault == "late_update", sim.updates == 1) << fault;
    if (sim.last.state == Message::FAILED) { EXPECT_TRUE(Marker("driver", dir).clear()); }
    gate().reserved = false;
  }
}

TEST_F(ForceExecution, OnlyLocalTurnMayReserve)
{
  Sim sim(dir);
  sim.tick();
  ASSERT_EQ(Message::AVAILABLE, sim.last.state);
  EXPECT_EQ(fixture().schedule.force_torques[0], sim.last.force_torques[0]);
  EXPECT_EQ(fixture().schedule.force_durations[0], sim.last.force_durations[0]);
  sim.cmd.force_torques[0] = -fixture().schedule.force_torques[0];
  sim.send();
  EXPECT_FALSE(gate().reserved);
  sim.cmd.force_torques[0] = fixture().schedule.force_torques[0];
  sim.cmd.force_durations[0] = std::nextafter(fixture().schedule.force_durations[0], 0.);
  sim.send();
  EXPECT_FALSE(gate().reserved);
  sim.cmd.force_durations[0] = fixture().schedule.force_durations[0];
  sim.cmd.release = true;
  sim.send();
  EXPECT_FALSE(gate().reserved);
  sim.cmd.release = false;
  sim.send();
  ASSERT_EQ(Message::READY, sim.last.state);
  sim.cmd.state = Message::CONSENT;
  sim.cmd.challenge = sim.last.challenge;
  sim.cmd.force_torques[0] = 0;
  sim.send();
  EXPECT_EQ(Message::FAILED, sim.last.state);
  EXPECT_EQ(0, sim.starts);
}

TEST_F(ForceExecution, BusyWrongProfileStaleAndReordered)
{
  Sim sim(dir);
  sim.fault = "busy";
  sim.send();
  sim.fault.clear();
  sim.cmd.profile = "wrong";
  sim.send();
  EXPECT_EQ(0, sim.last.challenge);
  sim.cmd.profile = "synthetic";
  sim.send();
  ASSERT_EQ(Message::READY, sim.last.state);
  sim.step();
  const auto challenge = sim.last.challenge;
  sim.send(); // duplicate
  sim.cmd.challenge = challenge + 1;
  sim.send();
  EXPECT_EQ(challenge, sim.last.challenge);
  for (int i = 0; i < 15; ++i) sim.step(0, false);
  sim.cmd.challenge = challenge;
  sim.send();
  EXPECT_EQ(Message::FAILED, sim.last.state);
  EXPECT_EQ(0, sim.starts);
}

TEST_F(ForceExecution, AnyUncertainResultInhibits)
{
  for (auto fault : {"watchdog", "start", "throw", "kick", "stop", "verify", "restore", "hung"})
  {
    SCOPED_TRACE(fault);
    Sim sim(dir);
    sim.fault = fault;
    sim.run();
    ASSERT_EQ(Message::FAILED, sim.last.state);
    EXPECT_EQ(1, sim.emergency);
    EXPECT_FALSE(sim.active);
    EXPECT_TRUE(gate().reserved);
    EXPECT_EQ(sim.fault == "restore" || sim.fault == "hung" ? 1 : 0, sim.resets);
    EXPECT_GE(sim.stops, sim.starts);
    if (sim.fault == "watchdog") { EXPECT_EQ(0, sim.starts); }
    EXPECT_TRUE(Marker("driver", dir).blocked());
    EXPECT_TRUE(Marker("driver", dir).clear());
  }
}

TEST_F(ForceExecution, RequireMeasuredBaselineAndPinnedOffsetAndPayload)
{
  Sim sim(dir);
  sim.cmd.tcp_offset[0] += 0.001;
  sim.send();
  sim.cmd.tcp_offset[0] = 0.1;
  sim.cmd.payload[0] += 0.1;
  sim.send();
  sim.cmd.payload[0] = 1;
  sim.t += 0.008;
  sim.offsetFeedback(sim.t, fixture().offset);
  sim.send();
  EXPECT_FALSE(gate().reserved);
  EXPECT_FALSE(sim.allowTrajectory(fixture().joints));
  EXPECT_EQ(0, sim.settles);
}

TEST_F(ForceExecution, TcpFaultsNeverReleaseReservation)
{
  for (auto fault : {"load", "slow_load", "late", "late_reset", "write", "missing", "wrong", "nochange", "stale",
                     "drift", "flange", "wrench", "reset", "post"})
  {
    SCOPED_TRACE(fault);
    Sim sim(dir);
    sim.fault = fault;
    sim.run();
    ASSERT_EQ(Message::FAILED, sim.last.state);
    EXPECT_TRUE(gate().reserved);
    EXPECT_EQ(1, sim.emergency);
    if (sim.fault != "late_reset" && sim.fault != "reset" && sim.fault != "post" && sim.fault != "flange" && sim.fault != "wrench")
    {
      EXPECT_EQ(0, sim.starts);
    }
    EXPECT_TRUE(Marker("driver", dir).clear());
  }
}

TEST(ForceTcp, DelayedRealTimeSwitchMustSettleIndependently)
{
  auto p = fixture();
  p.offset[4] = 0.4;
  TcpTracker tracker;
  Sample s = point(p, 1);
  tracker.report(1, 1, Six{}, s);
  ASSERT_TRUE(tracker.nominal(1, s));
  tracker.begin(s, p.offset, true);
  tracker.acknowledged(1);
  s = point(p, 1.1);
  tracker.report(s.time, s.time, p.offset, s);
  ASSERT_TRUE(tracker.toFlange(s, p.linear));  // RT still reports the flange
  EXPECT_FALSE(tracker.confirmed(s));
  for (int i = 0; i < 12; ++i)
  {
    s = point(p, 1.108 + i * 0.008);
    s.tcp = vector(transform(s.tcp) * transform(p.offset));
    ASSERT_TRUE(tracker.toFlange(s, p.linear));
    EXPECT_LT(transform(s.tcp).translation().norm(), 1e-10);
    if (i < 10) { EXPECT_FALSE(tracker.confirmed(s)); }
  }
  EXPECT_TRUE(tracker.confirmed(s));
  s = point(p, 1.204);
  EXPECT_FALSE(tracker.toFlange(s, p.linear));  // frame reversal
  tracker.report(s.time, s.time, Six{}, s);
  EXPECT_TRUE(tracker.invalid());
}

TEST(ForceTcp, OldOrReorderedBaselineCannotAdmit)
{
  TcpTracker tracker;
  Sample s = point(fixture(), 1);
  tracker.report(1, 1, Six{}, s);
  EXPECT_FALSE(tracker.nominal(1.26, s));
  tracker.report(1, 1.01, Six{}, s);
  tracker.reset();
  EXPECT_FALSE(tracker.nominal(1.01, s));
}

TEST_F(ForceExecution, InterruptedTurnCannotReplay)
{
  for (int reason = 0; reason < 7; ++reason)
  {
    SCOPED_TRACE(reason);
    Sim sim(dir);
    sim.send();
    for (int i = 0; i < 32; ++i) sim.step();
    ASSERT_EQ(Message::ACTIVE, sim.last.state);
    switch (reason)
    {
      case 0: sim.pause(); break;
      case 1: sim.cmd.state = Message::CANCEL; sim.send(); break;
      case 2: sim.t += 0.06; sim.tick(); break;
      case 3: sim.state(false); sim.state(true); sim.step(); break;
      case 4: sim.shutdown(); break;
      case 5: for (int i = 0; i < 14; ++i) sim.step(0, false); break;
      case 6: for (int i = 0; i < 400; ++i) sim.step(); break;
    }
    sim.cmd.state = Message::PREPARE;
    sim.send();
    EXPECT_EQ(Message::FAILED, sim.last.state);
    EXPECT_EQ(1, sim.starts);
    EXPECT_EQ(1, sim.stops);
    EXPECT_EQ(0, sim.resets);
    EXPECT_EQ(1, sim.emergency);
    EXPECT_TRUE(Marker("driver", dir).clear());
  }
}
}
}
