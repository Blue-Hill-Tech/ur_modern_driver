#pragma once

#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include "ur_modern_driver/ros/force_execution.h"
#include "ur_modern_driver/ros/service_stopper.h"

class ActionServer;
class RTDETrajectoryFollower;
class URScriptHandler;
class DashboardClient;

namespace force_turn
{
Profile parseProfile(XmlRpc::XmlRpcValue value);

class Session : public Execution, public Service, public URRTPacketConsumer
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Session(ActionServer& server, RTDETrajectoryFollower& follower, URScriptHandler& scripts,
          DashboardClient& dashboard);
  void onRobotStateChange(RobotState state) override;
  bool consume(RTState_V1_6__7&) override { return true; }
  bool consume(RTState_V1_8&) override { return true; }
  bool consume(RTState_V3_0__1&) override { return true; }
  bool consume(RTState_V3_2__3& packet) override;

private:
  void receive(const Message::ConstPtr& msg) { request(msg); }
  void pauseMessage(const std_msgs::Bool::ConstPtr& msg) { if (msg->data) pause(); }
  void timer(const ros::WallTimerEvent&) { tick(); }
  bool alive() const override { return ros::ok(); }
  double now() const override;
  void publish(const Message& msg) override { status_.publish(msg); }
  bool reserve() override;
  bool settle() override;
  bool arm() override;
  bool setLoad() override;
  bool setTcp(const Six& offset) override;
  bool startForce(const Six& frame, const Profile& profile) override;
  bool updateForce(double torque) override;
  bool kick() override;
  bool stopForce() override;
  void stopScript() override;
  bool stopped() override;
  bool restore() override;
  bool playing() override;
  void scriptActive(bool active) override;
  void emergencyStop() override;

  ActionServer& server_;
  RTDETrajectoryFollower& follower_;
  URScriptHandler& scripts_;
  DashboardClient& dashboard_;
  ros::NodeHandle nh_;
  ros::Publisher status_;
  ros::Subscriber requests_, pause_;
  ros::WallTimer timer_;
};
}
