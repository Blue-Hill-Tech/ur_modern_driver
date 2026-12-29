#include "ur_modern_driver/ros/force_session.h"
#include "ur_modern_driver/ros/action_server.h"
#include "ur_modern_driver/ros/rtde_trajectory_follower.h"
#include "ur_modern_driver/ros/dashboard_client.h"
#include <chrono>

namespace force_turn
{
double Session::now() const
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

namespace
{
double number(XmlRpc::XmlRpcValue& v)
{
  if (v.getType() == XmlRpc::XmlRpcValue::TypeInt) return int(v);
  if (v.getType() == XmlRpc::XmlRpcValue::TypeDouble) return double(v);
  throw std::invalid_argument("Expected numeric force profile field");
}

Six six(XmlRpc::XmlRpcValue& v)
{
  if (v.getType() != XmlRpc::XmlRpcValue::TypeArray || v.size() != 6)
    throw std::invalid_argument("Expected six elements");
  Six x;
  for (int i = 0; i < 6; ++i) x[i] = number(v[i]);
  return x;
}

Six coordinates(const cartesian_coord_t& p)
{
  return {{p.position.x, p.position.y, p.position.z, p.rotation.x, p.rotation.y, p.rotation.z}};
}
}

Profile parseProfile(XmlRpc::XmlRpcValue v)
{
  if (v.getType() != XmlRpc::XmlRpcValue::TypeStruct || v.size() != 22)
    throw std::invalid_argument("Wrong force profile keys");
  Profile p;
  p.name = std::string(v["name"]);
  p.action = int(v["action"]);
  const std::string mode = v["mode"];
  if (mode != "seat" && mode != "release") throw std::invalid_argument("Invalid force mode");
  p.release = mode == "release";
  p.entry = six(v["entry"]);
  p.joints = six(v["joints"]);
  p.offset = six(v["offset"]);
  auto& stages = v["stages"];
  auto& mask = v["compliance"];
  if (stages.getType() != XmlRpc::XmlRpcValue::TypeArray || stages.size() < 1 || stages.size() > 8 ||
      mask.getType() != XmlRpc::XmlRpcValue::TypeArray || mask.size() != 6)
    throw std::invalid_argument("Expected 1-8 stages and six compliance axes");
  for (int i = 0; i < stages.size(); ++i)
  {
    auto& stage = stages[i];
    if (stage.getType() != XmlRpc::XmlRpcValue::TypeArray || stage.size() != 2)
      throw std::invalid_argument("Expected torque, duration");
    p.schedule.force_torques.push_back(number(stage[0]));
    p.schedule.force_durations.push_back(number(stage[1]));
  }
  const Six targets = six(v["thresholds"]);
  for (int i = 0; i < 6; ++i)
  {
    if (mask[i].getType() != XmlRpc::XmlRpcValue::TypeBoolean)
      throw std::invalid_argument("Expected boolean compliance");
    p.schedule.force_compliance[i] = bool(mask[i]);
    p.schedule.distance_threshold[i] = targets[i] == 0 ? 0 : targets[i];
  }
  p.entry_yaw = number(v["entry_yaw"]);
  p.travel = number(v["travel"]);
  p.clearance = number(v["clearance"]);
  p.ceiling = number(v["ceiling"]);
  p.speed = number(v["speed"]);
  p.linear = number(v["linear"]);
  p.radial = number(v["radial"]);
  p.axial = number(v["axial"]);
  p.tilt = number(v["tilt"]);
  p.dwell = number(v["dwell"]);
  p.progress = number(v["progress"]);
  p.reserve = number(v["reserve"]);
  p.joint_range = number(v["joint_range"]);
  if (v.size() != 22 || !p.valid()) throw std::invalid_argument("Unsafe force profile");
  return p;
}

Session::Session(ActionServer& server, RTDETrajectoryFollower& follower, URScriptHandler& scripts,
                 DashboardClient& dashboard)
  : server_(server), follower_(follower), scripts_(scripts), dashboard_(dashboard)
{
  XmlRpc::XmlRpcValue pins;
  if (!ros::param::get("~force_hold_outputs", pins) || pins.getType() != XmlRpc::XmlRpcValue::TypeArray ||
      pins.size() < 1) throw std::invalid_argument("Missing force hold outputs");
  for (int i = 0; i < pins.size(); ++i)
  {
    if (pins[i].getType() != XmlRpc::XmlRpcValue::TypeInt || int(pins[i]) < 0 || int(pins[i]) >= 18 ||
        !gate().hold_outputs.insert(int(pins[i])).second)
      throw std::invalid_argument("Invalid force hold output");
  }
  XmlRpc::XmlRpcValue profiles;
  if (!ros::param::get("~force_robot_id", robot_) || robot_ <= 0 ||
      !ros::param::get("~force_profiles", profiles) ||
      profiles.getType() != XmlRpc::XmlRpcValue::TypeArray || profiles.size() == 0)
    throw std::invalid_argument("Missing force profiles or robot identity");
  double minimum, maximum;
  const std::string wrist = "/robot_description_planning/joint_limits/wrist_3_joint/";
  if (!ros::param::get(wrist + "min_position", minimum) || !ros::param::get(wrist + "max_position", maximum) ||
      !std::isfinite(minimum) || !std::isfinite(maximum) || minimum >= maximum)
    throw std::invalid_argument("Missing wrist planning limits");
  for (int i = 0; i < profiles.size(); ++i)
  {
    Profile p = parseProfile(profiles[i]);
    if (p.joints[5] - p.joint_range < minimum || p.joints[5] + p.joint_range > maximum)
      throw std::invalid_argument("Force profile exceeds wrist planning limits");
    if (!profiles_.emplace(p.action, p).second) throw std::invalid_argument("Duplicate force profile");
  }
  if (profiles_.size() != 2 || profiles_.begin()->second.release == profiles_.rbegin()->second.release ||
      profiles_.begin()->second.offset != profiles_.rbegin()->second.offset)
    throw std::invalid_argument("Both turns require the same qualified TCP");
  XmlRpc::XmlRpcValue load;
  if (!ros::param::get("~force_payload", load) || load.getType() != XmlRpc::XmlRpcValue::TypeArray ||
      load.size() != 4) throw std::invalid_argument("Missing fixed force payload");
  for (int i = 0; i < 4; ++i) payload_[i] = number(load[i]);
  const double cog = Eigen::Vector3d(payload_[1], payload_[2], payload_[3]).norm();
  if (!(payload_[0] > 0 && payload_[0] <= 3 && cog > 0 && cog <= 0.4))
    throw std::invalid_argument("Invalid fixed force payload");
  sequence_ = ros::WallTime::now().toNSec();
  server_.stop_pilot_trajectory = [this] { stopPilotTrajectory(); };
  server_.allow_after_force = [this](const Six& q) { return allowTrajectory(q); };
  status_ = nh_.advertise<Message>("ur_driver/force_status", 10);
  requests_ = nh_.subscribe("ur_driver/force_request", 10, &Session::receive, this);
  pause_ = nh_.subscribe("ur_driver/set_program_state", 20, &Session::pauseMessage, this);
  timer_ = nh_.createWallTimer(ros::WallDuration(0.008), &Session::timer, this);
}

void Session::onRobotStateChange(RobotState state)
{
  this->state(state == RobotState::Running);
}

bool Session::consume(RTState_V3_2__3& packet)
{
  Sample s;
  s.receipt = now();
  s.time = packet.time;
  s.normal = packet.robot_mode == 7 && packet.safety_mode == 1;
  s.playing = packet.program_state == 2;
  s.tcp = coordinates(packet.tool_vector_actual);
  s.speed = coordinates(packet.tcp_speed_actual);
  s.wrench = packet.tcp_force;
  s.q = packet.q_actual;
  s.qd = packet.qd_actual;
  s.stopped = packet.program_state == 1;
  feedback(s);
  return true;
}

bool Session::reserve() { return scripts_.isControlScriptActive() && server_.reserveForce(); }
bool Session::settle() { return follower_.get_control_interface()->servoStop(); }
bool Session::arm()
{
  auto& control = *follower_.get_control_interface();
  return control.isConnected() && control.isProgramRunning() && control.setWatchdog(10);
}

bool Session::setLoad()
{
  return follower_.get_control_interface()->setPayload(payload_[0], {payload_[1], payload_[2], payload_[3]});
}

bool Session::setTcp(const Six& offset)
{
  return follower_.get_control_interface()->setTcp(std::vector<double>(offset.begin(), offset.end()));
}

bool Session::startForce(const Six& frame, const Profile& p)
{
  const auto& mask = p.schedule.force_compliance;
  std::vector<double> limits{p.radial, p.radial, p.axial, p.tilt, p.tilt, p.tilt};
  for (size_t i = 0; i < limits.size(); ++i)
    if (mask[i]) limits[i] = i < 3 ? p.linear : p.speed;
  return follower_.get_control_interface()->forceModeStart(std::vector<double>(frame.begin(), frame.end()),
      std::vector<int>(mask.begin(), mask.end()), {0,0,0,0,0,p.schedule.force_torques.front()}, 2, limits);
}

bool Session::updateForce(double torque)
{
  return follower_.get_control_interface()->forceModeUpdate({0,0,0,0,0,torque});
}

bool Session::kick() { return follower_.get_control_interface()->kickWatchdog(); }
bool Session::stopForce() { return follower_.get_control_interface()->forceModeStop(); }
void Session::stopScript() { follower_.get_control_interface()->stopScript(); }
bool Session::stopped() { return !playing() && !dashboard_.programRunning(); }
bool Session::restore() { return follower_.get_control_interface()->reuploadScript(); }
bool Session::playing() { return follower_.get_control_interface()->isProgramRunning(); }
void Session::scriptActive(bool active) { scripts_.setControlScriptActive(active); }
void Session::emergencyStop() { dashboard_.stopProgram(); }
}  // namespace force_turn
