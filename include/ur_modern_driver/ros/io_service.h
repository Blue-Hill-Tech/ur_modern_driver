/*
 * Copyright 2017, 2018 Simon Rasmussen (refactor)
 *
 * Copyright 2015, 2016 Thomas Timm Andersen (original version)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once
#include "ur_modern_driver/ros/force_interlock.h"


#include <ros/ros.h>
#include <ur_msgs/SetIO.h>
#include <ur_msgs/SetIORequest.h>
#include <ur_msgs/SetIOResponse.h>
#include <ur_msgs/Digital.h>
#include <ur_msgs/SetPayload.h>
#include <ur_msgs/SetPayloadRequest.h>
#include <ur_msgs/SetPayloadResponse.h>
#include "ur_modern_driver/log.h"
#include "ur_modern_driver/ur/commander.h"

class IOService
{
private:
  ros::NodeHandle nh_;
  URCommander& commander_;
  ros::ServiceServer io_service_;
  ros::Subscriber digital_io_cb_;
  ros::ServiceServer payload_service_;

  void setDigitalIO(ur_msgs::DigitalConstPtr msg)
  {
    if (!force_turn::gate().allowDigital(msg->pin, msg->state)) return;
    bool flag = msg->state > 0.0 ? true : false;
    commander_.setDigitalOut(msg->pin, flag);
    LOG_INFO("setIO called with [%d] -> %g", msg->pin, msg->state);
  }

  bool setIO(ur_msgs::SetIORequest& req, ur_msgs::SetIOResponse& resp)
  {
    LOG_INFO("setIO called with [%d, %d] -> %g with latency: %ld [ms]", req.fun, req.pin, req.state, std::lround((ros::Time::now() - req.stamp).toSec() * 1000));
    bool res = false;
    if (force_turn::gate().blocked())
    {
      const bool off = req.fun == ur_msgs::SetIO::Request::FUN_SET_DIGITAL_OUT &&
                       force_turn::gate().allowDigital(req.pin, req.state);
      const bool analog_off = req.fun == ur_msgs::SetIO::Request::FUN_SET_ANALOG_OUT &&
                              req.pin >= 0 && req.pin < 2 && req.state == 0;
      if (!off && !analog_off) return false;
    }
    bool flag = req.state > 0.0 ? true : false;
    switch (req.fun)
    {
      case ur_msgs::SetIO::Request::FUN_SET_DIGITAL_OUT:
        res = commander_.setDigitalOut(req.pin, flag);
        break;
      case ur_msgs::SetIO::Request::FUN_SET_ANALOG_OUT:
        res = commander_.setAnalogOut(req.pin, req.state);
        break;
      case ur_msgs::SetIO::Request::FUN_SET_TOOL_VOLTAGE:
        res = commander_.setToolVoltage(static_cast<uint8_t>(req.state));
        break;
      case ur_msgs::SetIO::Request::FUN_SET_FLAG:
        res = commander_.setFlag(req.pin, flag);
        break;
      default:
        LOG_WARN("Invalid setIO function called (%d)", req.fun);
    }

    return (resp.success = res);
  }

  bool setPayload(ur_msgs::SetPayloadRequest& req, ur_msgs::SetPayloadResponse& resp)
  {
    if (force_turn::gate().enabled || force_turn::gate().blocked()) return false;
    LOG_INFO("setPayload called");
    // TODO check min and max payload?
    return (resp.success = commander_.setPayload(req.payload));
  }

public:
  IOService(URCommander& commander)
    : commander_(commander)
    , io_service_(nh_.advertiseService("ur_driver/set_io", &IOService::setIO, this))
    , digital_io_cb_(nh_.subscribe("/ur_driver/set_digital_io", 20, &IOService::setDigitalIO, this))
    , payload_service_(nh_.advertiseService("ur_driver/set_payload", &IOService::setPayload, this))
  {
  }
};