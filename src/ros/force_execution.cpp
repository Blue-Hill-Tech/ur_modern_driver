#include "ur_modern_driver/ros/force_execution.h"
#include <cstdio>
#include <stdexcept>

namespace force_turn
{
void Execution::state(bool running)
{
  std::lock_guard<std::mutex> lock(mutex_);
  running_ = running;
  if (!running) safety_loss_ = true;
}

void Execution::feedback(const Sample& s)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const double elapsed = s.time - sample_.time;
  if (!s.healthy() || elapsed <= 0 || elapsed > 0.04 || s.receipt - sample_.receipt > 0.04 ||
      (require_playing_ && !s.playing))
  {
    invalid_ = true;
    still_since_ = 0;
  }
  if (watching_)
  {
    result_ = monitor_.observe(s, braking_);
    if (result_ == Monitor::VIOLATION) invalid_ = true;
  }
  if (!s.stationary() || !s.healthy()) still_since_ = 0;
  else if (still_since_ == 0) still_since_ = s.receipt;
  sample_ = s;
}

bool Execution::allowTrajectory(const Six& q)
{
  if (!check_start_) return true;
  std::lock_guard<std::mutex> lock(mutex_);
  if (!running_ || !sample_.healthy() || !sample_.stationary() || !sample_.playing ||
      now() - sample_.receipt > 0.04) return false;
  for (size_t i = 0; i < 6; ++i)
    if (std::abs(q[i] - sample_.q[i]) > 0.01) return false;
  check_start_ = false;
  return true;
}

bool Execution::valid()
{
  std::lock_guard<std::mutex> lock(mutex_);
  const double t = now();
  // Never stretch a live force lease. After a verified stop, synchronous script
  // teardown and restore have separate deadlines and cannot issue force.
  const bool inactive = phase_ == STOPPING || phase_ == RESTORING;
  return alive() && running_ && !safety_loss_ && !invalid_ && t < deadline_ && (inactive || t < lease_) &&
         std::abs(sample_.receipt - sample_.time - clock_offset_) <= 0.04 &&
         t - sample_.receipt <= 0.04 && sample_.healthy() && (!require_playing_ || sample_.playing);
}

void Execution::respond(int state)
{
  reply_.state = state;
  reply_.challenge = ++sequence_;
  publish(reply_);
}

void Execution::request(const Message::ConstPtr& req)
{
  if (req->robot_id != robot_ || req->session.empty() || req->session.size() > 80 ||
      req->action_id <= 0 || req->action_id > INT32_MAX || phase_ == FAULT) return;
  if (phase_ == IDLE)
  {
    auto p = profiles_.find(req->action_id);
    if (req->state != Message::PREPARE || req->session == reply_.session || p == profiles_.end() || p->second.name != req->profile ||
        req->torque != p->second.torque || req->timeout != p->second.timeout || req->release != p->second.release ||
        !running_ || !reserve()) return;
    phase_ = PREPARED;
    profile_ = p->second;
    reply_ = *req;
    reply_.reason.clear();
    deadline_ = lease_ = now() + 0.4;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (running_) safety_loss_ = false;
      still_since_ = 0;
      clock_offset_ = sample_.receipt - sample_.time;
      invalid_ = false;
      require_playing_ = true;
    }
    try
    {
      if (!marker_.claim() || !valid() || !settle() || !valid())
        return fail("Failed to settle before turn");
      lease_ = now() + 0.1;
      respond(Message::READY);
    }
    catch (...) { fail("Preparation exception"); }
    return;
  }
  if (req->session != reply_.session || req->action_id != reply_.action_id || req->profile != reply_.profile) return;
  if (req->state == Message::CANCEL) return fail("Cancelled");
  if (req->torque != profile_.torque || req->timeout != profile_.timeout || req->release != profile_.release)
    return fail("Profile changed during turn");
  if (req->state != Message::CONSENT || req->challenge != reply_.challenge) return;
  try
  {
    if (!valid()) return fail("Late or unsafe consent");
    lease_ = now() + 0.1;
    if (phase_ == PREPARED)
    {
      bool settled;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        settled = still_since_ > 0 && now() - still_since_ >= 0.08;
      }
      if (settled) begin();
    }
    if (phase_ != FAULT)
      respond(phase_ == PREPARED ? Message::READY : phase_ == DRIVING ? Message::ACTIVE : Message::VERIFYING);
  }
  catch (...) { fail("Force start exception"); }
}

void Execution::begin()
{
  Six frame;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!monitor_.enter(profile_, sample_)) throw std::runtime_error("Unqualified entry pose");
    frame = vector(monitor_.frame());
    watching_ = true;
    braking_ = false;
    result_ = Monitor::MOVING;
  }
  if (!valid()) return fail("State changed before setup");
  watchdog_ = true;
  if (!arm() || !valid() || !kick() || !valid()) return fail("Watchdog setup failed");
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!monitor_.enter(profile_, sample_)) throw std::runtime_error("Moved during setup");
    frame = vector(monitor_.frame());
  }
  if (!valid()) return fail("State changed during setup");
  deadline_ = now() + profile_.timeout;
  attempted_ = true;
  phase_ = DRIVING;
  if (!startForce(frame, profile_) || !valid() || !kick() || !valid())
    fail("Force start failed or unconfirmed");
}

void Execution::stop()
{
  if (!kick() || !valid()) return fail("Watchdog failure before stop");
  {
    std::lock_guard<std::mutex> lock(mutex_);
    braking_ = true;
    still_since_ = 0;
  }
  if (!stopForce() || !valid()) return fail("Force stop not acknowledged");
  attempted_ = false;
  if (!kick() || !valid()) return fail("Watchdog failure after stop");
  phase_ = BRAKING;
  phase_start_ = now();
  deadline_ = phase_start_ + 1.5;
}

void Execution::advance()
{
  if (!valid()) return fail("Unsafe, stale, interrupted or expired turn");
  if (phase_ == PREPARED) return;
  bool goal, settled, active, off, fresh;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    goal = result_ == Monitor::GOAL;
    settled = still_since_ > 0 && now() - still_since_ >= 0.08;
    active = sample_.playing;
    off = sample_.stopped;
    fresh = sample_.receipt > phase_start_;
  }
  if (phase_ == DRIVING && goal) return stop();
  if (phase_ == DRIVING || phase_ == BRAKING)
  {
    if (!kick() || !valid()) return fail("Watchdog failure");
    if (phase_ == BRAKING && settled && goal)
    {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        require_playing_ = false;
      }
      phase_ = STOPPING;
      deadline_ = now() + 2.5;
      stopScript();
      scriptActive(false);
      phase_start_ = now();
    }
  }
  else if (phase_ == STOPPING && fresh && off)
  {
    if (!stopped() || !valid()) return fail("Script stop uncertain");
    phase_ = RESTORING;
    deadline_ = now() + 2.5;
    if (!restore() || !valid()) return fail("RTDE restore failed");
    phase_start_ = now();
  }
  else if (phase_ == RESTORING && fresh && active && goal && settled && playing())
  {
    if (!valid()) return fail("Lost state during restore");
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (invalid_ || result_ != Monitor::GOAL || !sample_.stationary() || !sample_.playing)
        throw std::runtime_error("Final turn check failed");
      watching_ = false;
      require_playing_ = false;
    }
    if (!marker_.clear()) return fail("Failed to clear force marker");
    watchdog_ = false;
    scriptActive(true);
    check_start_ = true;
    phase_ = IDLE;
    gate().reserved = false;
    respond(Message::SUCCESS);
  }
}

void Execution::tick()
{
  if (phase_ == FAULT) return;
  if (phase_ == IDLE)
  {
    if (now() < broadcast_) return;
    broadcast_ = now() + 0.25;
    for (const auto& item : profiles_)
    {
      Message ready;
      ready.state = Message::AVAILABLE;
      ready.robot_id = robot_;
      ready.action_id = item.first;
      ready.profile = item.second.name;
      ready.torque = item.second.torque;
      ready.timeout = item.second.timeout;
      ready.release = item.second.release;
      publish(ready);
    }
    return;
  }
  try
  {
    advance();
    if (phase_ != FAULT && phase_ != IDLE) publish(reply_);
  }
  catch (...) { fail("Force execution exception"); }
}

void Execution::fail(const char* reason)
{
  if (phase_ == FAULT || phase_ == IDLE) return;
  phase_ = FAULT;
  std::fprintf(stderr, "Force motion inhibited pending manual inspection: %s\n", reason);
  // The watchdog remains unfed. Stop independently of a stuck control script.
  try { emergencyStop(); } catch (...) { std::fputs("Dashboard stop unconfirmed\n", stderr); }
  if (attempted_)
  {
    try { if (!stopForce()) std::fputs("Force stop unconfirmed\n", stderr); }
    catch (...) { std::fputs("Force stop threw\n", stderr); }
  }
  if (watchdog_)
  {
    try { stopScript(); } catch (...) { std::fputs("Script stop threw\n", stderr); }
  }
  scriptActive(false);
  reply_.reason = reason;
  respond(Message::FAILED);
}

void Execution::stopPilotTrajectory()
{
  if (phase_ != IDLE) return;  // Active turns use their own stop and verification.
  phase_ = FAULT;
  try { if (settle()) return; } catch (...) {}
  std::fputs("Pilot trajectory stop unconfirmed. Requesting program stop.\n", stderr);
  try { emergencyStop(); } catch (...) { std::fputs("Dashboard stop unconfirmed\n", stderr); }
}

void Execution::shutdown() { fail("Driver shutdown"); }
void Execution::pause() { fail("Driver pause"); }
}  // namespace force_turn
