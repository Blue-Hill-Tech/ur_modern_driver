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
    cmd.torque = fixture().torque;
    cmd.timeout = fixture().timeout;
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
  int loads = 0, switches = 0, packets = 0;
  Six tcp{};
  bool setLoad() override
  {
    EXPECT_EQ(loads, switches);
    ++loads;
    return fault != "load";
  }
  bool setTcp(const Six& offset) override
  {
    ++switches;
    EXPECT_EQ(loads, switches);
    EXPECT_EQ(switches == 1 ? fixture().offset : Six{}, offset);
    if (fault == "late") t += 0.11;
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
    sample.playing = script;
    sample.stopped = !script;
    sample.tcp = vector(transform(sample.tcp) * transform(tcp));
    if (fault == "drift" && switches) sample.q[3] = 0.01;
    if (fault == "flange" && starts) sample.speed[5] = 0.7;
    if (fault == "wrench" && starts) { sample.wrench[1] = 200; sample.wrench[5] = 30; }
    feedback(sample);
    if (++packets % 12 == 0 && fault != "missing")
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

TEST_F(ForceExecution, OnlyLocalTurnMayReserve)
{
  Sim sim(dir);
  sim.tick();
  ASSERT_EQ(Message::AVAILABLE, sim.last.state);
  EXPECT_EQ(fixture().torque, sim.last.torque);
  EXPECT_EQ(fixture().timeout, sim.last.timeout);
  sim.cmd.torque = -fixture().torque;
  sim.send();
  EXPECT_FALSE(gate().reserved);
  sim.cmd.torque = fixture().torque;
  sim.cmd.timeout = std::nextafter(fixture().timeout, 0.);
  sim.send();
  EXPECT_FALSE(gate().reserved);
  sim.cmd.timeout = fixture().timeout;
  sim.cmd.release = true;
  sim.send();
  EXPECT_FALSE(gate().reserved);
  sim.cmd.release = false;
  sim.send();
  ASSERT_EQ(Message::READY, sim.last.state);
  sim.cmd.state = Message::CONSENT;
  sim.cmd.challenge = sim.last.challenge;
  sim.cmd.torque = 0;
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
  for (auto fault : {"load", "late", "write", "missing", "wrong", "nochange", "stale",
                     "drift", "flange", "wrench", "reset", "post"})
  {
    SCOPED_TRACE(fault);
    Sim sim(dir);
    sim.fault = fault;
    sim.run();
    ASSERT_EQ(Message::FAILED, sim.last.state);
    EXPECT_TRUE(gate().reserved);
    EXPECT_EQ(1, sim.emergency);
    if (sim.fault != "reset" && sim.fault != "post" && sim.fault != "flange" && sim.fault != "wrench")
    {
      EXPECT_EQ(0, sim.starts);
    }
    EXPECT_TRUE(Marker("driver", dir).clear());
  }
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
