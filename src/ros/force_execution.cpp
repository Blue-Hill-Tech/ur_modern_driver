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

void Execution::offsetFeedback(double stamp, const Six& offset)
{
  std::lock_guard<std::mutex> lock(mutex_);
  tcp_.report(stamp, now(), offset, sample_);
}

void Execution::feedback(Sample s)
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
    if (!tcp_.toFlange(s, profile_.linear)) invalid_ = true;
    result_ = monitor_.observe(s, braking_);
    if (result_ == Monitor::VIOLATION || (finish_dwell_ && !braking_ && !monitor_.dwelling())) invalid_ = true;
  }
  if (!s.stationary() || !s.healthy()) still_since_ = 0;
  else if (still_since_ == 0) still_since_ = s.receipt;
  sample_ = s;
}

bool Execution::allowTrajectory(const Six& q)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (phase_ != IDLE || !tcp_.nominal(now(), sample_) || now() - sample_.receipt > 0.04) return false;
  if (!check_start_) return true;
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
  const bool inactive = phase_ == STOPPING || phase_ == RESTORING || phase_ == CONFIRMING;
  return !tcp_.invalid() && tcp_.fresh(t, sample_) && alive() && running_ && !safety_loss_ && !invalid_ && t < deadline_ && (inactive || t < lease_) &&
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
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!tcp_.nominal(now(), sample_) || now() - sample_.receipt > 0.04) return;
      tcp_.reset();
    }
    if (gate().tool_changed || (gate().enabled && !Marker("pilot").blocked())) return;
    if (req->state == Message::CHECK)
    {
      // Serialized with script and payload callbacks. Probe ownership without
      // touching the arm, after the application has claimed the pilot marker.
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!running_ || !sample_.healthy() || !sample_.stationary() || !sample_.playing ||
            !tcp_.nominal(now(), sample_) || now() - sample_.receipt > 0.04) return;
      }
      if (req->payload != payload_ || !reserve()) return;
      gate().reserved = false;
      Message reply = *req;
      reply.state = Message::CLEAR;
      publish(reply);
      return;
    }
    auto p = profiles_.find(req->action_id);
    if (req->state != Message::PREPARE || req->session == reply_.session || p == profiles_.end() || p->second.name != req->profile ||
        !sameSchedule(*req, p->second.schedule) || req->release != p->second.release ||
        req->payload != payload_ || !std::equal(req->tcp_offset.begin(), req->tcp_offset.end(), p->second.offset.begin()) ||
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
  if (req->tcp_offset != reply_.tcp_offset || req->payload != payload_ ||
      !sameSchedule(*req, profile_.schedule) || req->release != profile_.release)
    return fail("Profile changed during turn");
  if (req->state != Message::CONSENT || req->challenge != reply_.challenge) return;
  try
  {
    if (!valid()) return fail("Late or unsafe consent");
    lease_ = now() + 0.1;
    onConsent();
    if (phase_ != FAULT)
      respond(phase_ < DRIVING ? Message::READY : phase_ == DRIVING ? Message::ACTIVE : Message::VERIFYING);
  }
  catch (...) { fail("Force or TCP command exception"); }
}

void Execution::onConsent()
{
  bool settled, confirmed;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    settled = still_since_ > 0 && now() - still_since_ >= 0.08;
    confirmed = tcp_.confirmed(sample_);
  }
  if (phase_ == PREPARED && settled)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!monitor_.enter(profile_, sample_)) throw std::runtime_error("Unqualified entry pose");
      finish_dwell_ = false;
      watching_ = true;
      braking_ = false;
      result_ = Monitor::MOVING;
    }
    watchdog_ = true;
    if (!valid() || !arm() || !valid() || !kick() || !valid()) return fail("Watchdog setup failed");
    phase_ = LOAD;
    deadline_ = now() + 1;
  }
  else if (phase_ == LOAD || phase_ == UNLOAD)
  {
    if (!settled || !kick() || !valid() || !setLoad() || !valid() || !kick() || !valid())
      return fail("Fixed tool payload unconfirmed");
    phase_ = phase_ == LOAD ? SETTING : RESETTING;
  }
  else if (phase_ == SETTING || phase_ == RESETTING)
  {
    if (!settled) return fail("Motion before TCP change");
    switchTcp(phase_ == SETTING);
  }
  else if (phase_ == SWITCHING && settled && confirmed)
    begin();
  else if (phase_ == RETURNING && settled && confirmed)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (result_ != Monitor::GOAL || !sample_.stationary() || !tcp_.confirmed(sample_))
        throw std::runtime_error("Unverified return to flange");
      tcp_.finish();
      require_playing_ = false;
    }
    if (!valid()) return fail("Lost authority before teardown");
    phase_ = STOPPING;
    deadline_ = now() + 2.5;
    stopScript();
    scriptActive(false);
    phase_start_ = now();
  }
}

void Execution::switchTcp(bool to_basket)
{
  if (!kick() || !valid()) return fail("Watchdog before TCP change");
  Six target;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!sample_.stationary() || (to_basket ? !monitor_.enter(profile_, sample_) : result_ != Monitor::GOAL))
      throw std::runtime_error("Arm moved before TCP change");
    tcp_.begin(sample_, profile_.offset, to_basket);
    target = to_basket ? profile_.offset : tcp_.original();
  }
  if (!valid() || !setTcp(target) || !valid()) return fail("TCP command unconfirmed");
  {
    std::lock_guard<std::mutex> lock(mutex_);
    tcp_.acknowledged(sample_.time);
    still_since_ = 0;
  }
  if (!kick() || !valid()) return fail("Watchdog after TCP change");
  phase_ = to_basket ? SWITCHING : RETURNING;
}

void Execution::begin()
{
  Six frame;
  if (!kick() || !valid()) return fail("Watchdog before force");
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!tcp_.confirmed(sample_) || !monitor_.enter(profile_, sample_))
      throw std::runtime_error("Unqualified basket TCP");
    tcp_.finish();
    frame = vector(monitor_.frame());
    finish_dwell_ = false;
  }
  if (!valid()) return fail("State changed during setup");
  stage_ = 0;
  const double start = now();
  deadline_ = start + turnDuration(profile_.schedule);
  stage_end_ = start + profile_.schedule.force_durations.front();
  attempted_ = true;
  phase_ = DRIVING;
  if (!startForce(frame, profile_) || !valid() || !kick() || !valid())
    fail("Force start failed or unconfirmed");
}

void Execution::changeStage()
{
  if (!kick() || !valid()) return fail("Stage watchdog failure");
  const auto& schedule = profile_.schedule;
  const double limit = stage_end_ + 0.04;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // A goal arriving during the watchdog call must not be followed by
    // another torque increment, even if the next sample slips.
    if (result_ == Monitor::GOAL || monitor_.dwelling())
    {
      finish_dwell_ = true;
      return;
    }
    if (finish_dwell_ || now() > limit || stage_+1 >= schedule.force_torques.size() ||
        !monitor_.progressing() || invalid_ || now() - sample_.receipt > 0.04)
      throw std::runtime_error("Stalled, late or interrupted stage");
    monitor_.nextStage();
  }
  ++stage_;
  stage_end_ += schedule.force_durations[stage_];
  if (!valid() || now() > limit || !updateForce(schedule.force_torques[stage_]) ||
      !valid() || now() > limit || !kick() || !valid()) fail("Stage update failed or late");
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
  if (phase_ == DRIVING && now() >= stage_end_) return changeStage();
  if (phase_ >= LOAD && phase_ <= RETURNING)
  {
    if (!kick() || !valid()) return fail("Watchdog failure");
    if (phase_ == BRAKING && settled && goal)
    {
      phase_ = UNLOAD;
      deadline_ = now() + 1;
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
  else if (phase_ == RESTORING && fresh && active && playing())
  {
    // Reupload may return before the new script starts. Only a subsequent
    // controller report can attest to its TCP. Payload remains a fixture check.
    if (!valid()) return fail("Lost state while restarting script");
    std::lock_guard<std::mutex> lock(mutex_);
    if (!sample_.playing) throw std::runtime_error("Script stopped during restart");
    require_playing_ = true;
    phase_ = CONFIRMING;
    tcp_.acknowledged(sample_.time);
    still_since_ = 0;
  }
  else if (phase_ == CONFIRMING && fresh && active && goal && settled && playing())
  {
    if (!valid()) return fail("Lost state during restore");
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!tcp_.confirmed(sample_)) return;
      if (!tcp_.nominal(now(), sample_) || invalid_ || result_ != Monitor::GOAL || !sample_.stationary() || !sample_.playing)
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
    if (gate().tool_changed || now() < broadcast_) return;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!tcp_.nominal(now(), sample_) || now() - sample_.receipt > 0.04) return;
    }
    broadcast_ = now() + 0.25;
    for (const auto& item : profiles_)
    {
      Message ready;
      ready.state = Message::AVAILABLE;
      ready.robot_id = robot_;
      ready.action_id = item.first;
      ready.profile = item.second.name;
      ready.payload = payload_;
      std::copy(item.second.offset.begin(), item.second.offset.end(), ready.tcp_offset.begin());
      copySchedule(ready, item.second.schedule);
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
  reply_.reason = std::string(reason) + ". Inspect TCP, payload and arm before manual recovery";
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
