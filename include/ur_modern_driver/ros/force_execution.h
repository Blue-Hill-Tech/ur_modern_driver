#pragma once

#include <atomic>
#include <map>
#include <mutex>
#include <ur_modern_driver/ForceMove.h>
#include "ur_modern_driver/ros/force_turn.h"
#include "ur_modern_driver/ros/force_interlock.h"

namespace force_turn
{
using Message = ur_modern_driver::ForceMove;

// Single callback thread, except feedback() and state() from the two packet consumers.
class Execution
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  virtual ~Execution() = default;
  void shutdown();
  void state(bool running);
  void feedback(Sample s);
  void offsetFeedback(double stamp, const Six& offset);
  void request(const Message::ConstPtr& req);
  void tick();
  void pause();
  void stopPilotTrajectory();
  bool allowTrajectory(const Six& q);

protected:
  explicit Execution(const std::string& dir = Marker::home()) : marker_("driver", dir) {}
  virtual bool alive() const = 0;
  virtual double now() const = 0;
  virtual void publish(const Message& message) = 0;
  virtual bool reserve() = 0;
  virtual bool settle() = 0;
  virtual bool arm() = 0;
  virtual bool setLoad() = 0;
  virtual bool setTcp(const Six& offset) = 0;
  virtual bool startForce(const Six& frame, const Profile& profile) = 0;
  virtual bool updateForce(double torque) = 0;
  virtual bool kick() = 0;
  virtual bool stopForce() = 0;
  virtual void stopScript() = 0;
  virtual bool stopped() = 0;
  virtual bool restore() = 0;
  virtual bool playing() = 0;
  virtual void scriptActive(bool active) = 0;
  virtual void emergencyStop() = 0;

  boost::array<double, 4> payload_{};
  int robot_ = 0;
  std::map<int, Profile> profiles_;
  uint64_t sequence_ = 0;

private:
  void fail(const char* reason);
  void begin();
  void changeStage();
  size_t stage_ = 0;
  double stage_end_ = 0;
  bool finish_dwell_ = false;
  void switchTcp(bool to_basket);
  void onConsent();
  void stop();
  void advance();
  bool valid();
  void respond(int state);
  Marker marker_;
  Message reply_;
  Profile profile_;
  double clock_offset_ = 0;
  double lease_ = 0, deadline_ = 0, broadcast_ = 0, phase_start_ = 0;
  bool attempted_ = false, watchdog_ = false, check_start_ = false;
  enum Phase { IDLE, PREPARED, LOAD, SETTING, SWITCHING, DRIVING, BRAKING, UNLOAD, RESETTING, RETURNING, STOPPING, RESTORING, CONFIRMING, FAULT };
  Phase phase_ = IDLE;

  // The RT and secondary consumers never wait for vendor calls or ROS publication.
  std::mutex mutex_;
  Sample sample_;
  TcpTracker tcp_;
  Monitor monitor_;
  Monitor::Result result_ = Monitor::MOVING;
  double still_since_ = 0;
  bool invalid_ = false, watching_ = false, braking_ = false, require_playing_ = false;
  std::atomic<bool> running_{false}, safety_loss_{false};
};
}
