/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2020-2021, Dataspeed Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Dataspeed Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

#include "JoystickDemo.hpp"

#include <algorithm> // std::clamp()

namespace ds_dbw_joystick_demo {

using namespace ds_dbw_msgs::msg;

bool steerLpfCmd(uint8_t cmd_type) {
  switch (cmd_type) {
    case SteeringCmd::CMD_TORQUE:    return false;
    case SteeringCmd::CMD_ANGLE:     return true;
    case SteeringCmd::CMD_CURVATURE: return true;
    case SteeringCmd::CMD_YAW_RATE:  return true;
    case SteeringCmd::CMD_PERCENT:   return true;
    default: return false;
  }
}
float steerDefaultMax(uint8_t cmd_type) {
  switch (cmd_type) {
    case SteeringCmd::CMD_NONE:      return 0;
    case SteeringCmd::CMD_TORQUE:    return 8;     // Nm
    case SteeringCmd::CMD_ANGLE:     return 500;   // deg
    case SteeringCmd::CMD_CURVATURE: return 0.201; // 1/m
    case SteeringCmd::CMD_YAW_RATE:  return 5.01;  // rad/s
    case SteeringCmd::CMD_PERCENT:   return 100.1; // %
    default: return 0;
  }
}
float brakeDefaultMin(uint8_t cmd_type) {
  switch (cmd_type) {
    case BrakeCmd::CMD_NONE:      return 0;
    case BrakeCmd::CMD_PRESSURE:  return 0;   // bar
    case BrakeCmd::CMD_TORQUE:    return 0;   // Nm
    case BrakeCmd::CMD_ACCEL:     return 0.1; // m/s^2
    case BrakeCmd::CMD_ACCEL_ACC: return 0.1; // m/s^2
    case BrakeCmd::CMD_ACCEL_AEB: return 0.1; // m/s^2
    case BrakeCmd::CMD_PEDAL_RAW: return 10;  // %
    case BrakeCmd::CMD_PERCENT:   return 0;   // %
    default: return 0;
  }
}
float brakeDefaultMax(uint8_t cmd_type) {
  switch (cmd_type) {
    case BrakeCmd::CMD_NONE:      return 0;
    case BrakeCmd::CMD_PRESSURE:  return 100;  // bar
    case BrakeCmd::CMD_TORQUE:    return 5000; // Nm
    case BrakeCmd::CMD_ACCEL:     return -8.0; // m/s^2
    case BrakeCmd::CMD_ACCEL_ACC: return -8.0; // m/s^2
    case BrakeCmd::CMD_ACCEL_AEB: return -8.0; // m/s^2
    case BrakeCmd::CMD_PEDAL_RAW: return  90;  // %
    case BrakeCmd::CMD_PERCENT:   return  80;  // %
    default: return 0;
  }
}
float thrtlDefaultMin(uint8_t cmd_type) {
  switch (cmd_type) {
    case ThrottleCmd::CMD_NONE:      return 0;
    case ThrottleCmd::CMD_PEDAL_RAW: return 10; // %
    case ThrottleCmd::CMD_PERCENT:   return 0;  // %
    default: return 0;
  }
}
float thrtlDefaultMax(uint8_t cmd_type) {
  switch (cmd_type) {
    case ThrottleCmd::CMD_NONE:      return 0;
    case ThrottleCmd::CMD_PEDAL_RAW: return 90;    // %
    case ThrottleCmd::CMD_PERCENT:   return 100.1; // %
    default: return 0;
  }
}
float ulcDefaultSpeedMax(uint8_t cmd_type) {
  switch (cmd_type) {
    case UlcCmd::CMD_NONE:     return 0;
    case UlcCmd::CMD_VELOCITY: return 10; // m/s
    case UlcCmd::CMD_ACCEL:    return 0;
    default: return 0;
  }
}
float ulcDefaultAccel(uint8_t cmd_type) {
  switch (cmd_type) {
    case UlcCmd::CMD_NONE:     return 0;
    case UlcCmd::CMD_VELOCITY: return 0; // m/s^2 (auto)
    case UlcCmd::CMD_ACCEL:    return 3; // m/s^2
    default: return 0;
  }
}
float ulcDefaultDecel(uint8_t cmd_type) {
  switch (cmd_type) {
    case UlcCmd::CMD_NONE:     return 0;
    case UlcCmd::CMD_VELOCITY: return 0; // m/s^2 (auto)
    case UlcCmd::CMD_ACCEL:    return 5; // m/s^2
    default: return 0;
  }
}

JoystickDemo::JoystickDemo(const rclcpp::NodeOptions &options) : rclcpp::Node("joy_demo", options) {
  startup_stamp_ = ros_clock_.now();

  joy_.axes.resize(AXIS_COUNT_X, 0);
  joy_.buttons.resize(BTN_COUNT_X, 0);

  enable_ = declare_parameter("enable", enable_);
  ignore_ = declare_parameter("ignore", ignore_);

  steer_ = declare_parameter("steer", steer_);
  brake_ = declare_parameter("brake", brake_);
  thrtl_ = declare_parameter("thrtl", thrtl_);
  shift_ = declare_parameter("shift", shift_);
  misc_ = declare_parameter("misc", misc_);
  ulc_ = declare_parameter("ulc", ulc_);

  steer_cmd_type_ = steerCmdType(declare_parameter("steer_cmd_type", ""));
  brake_cmd_type_ = brakeCmdType(declare_parameter("brake_cmd_type", ""));
  thrtl_cmd_type_ = thrtlCmdType(declare_parameter("thrtl_cmd_type", ""));
  ulc_cmd_type_ = ulcCmdType(declare_parameter("ulc_cmd_type", ""));
  if (ulc_ && ulc_cmd_type_ == UlcCmd::CMD_ACCEL) {
    brake_ = false;
    thrtl_ = false;
  }

  steer_control_mode_ = steerControlMode(declare_parameter("steer_control_mode", ""));

  steer_max_ = steerDefaultMax(steer_cmd_type_);
  brake_min_ = brakeDefaultMin(brake_cmd_type_);
  brake_max_ = brakeDefaultMax(brake_cmd_type_);
  thrtl_min_ = thrtlDefaultMin(thrtl_cmd_type_);
  thrtl_max_ = thrtlDefaultMax(thrtl_cmd_type_);
  try { steer_max_ = declare_parameter("steer_max", steer_max_); } catch (...) {}
  try { brake_max_ = declare_parameter("brake_max", brake_max_); } catch (...) {}
  try { brake_min_ = declare_parameter("brake_min", brake_min_); } catch (...) {}
  try { thrtl_max_ = declare_parameter("thrtl_max", thrtl_max_); } catch (...) {}
  try { thrtl_min_ = declare_parameter("thrtl_min", thrtl_min_); } catch (...) {}

  steer_rate_ = declare_parameter("steer_rate", steer_rate_);
  steer_accel_ = declare_parameter("steer_accel", steer_accel_);
  brake_inc_ = declare_parameter("brake_inc", brake_inc_);
  brake_dec_ = declare_parameter("brake_dec", brake_dec_);
  thrtl_inc_ = declare_parameter("thrtl_inc", thrtl_inc_);
  thrtl_dec_ = declare_parameter("thrtl_dec", thrtl_dec_);

  ulc_speed_ = ulcDefaultSpeedMax(ulc_cmd_type_);
  ulc_accel_ = ulcDefaultAccel(ulc_cmd_type_);
  ulc_decel_ = ulcDefaultDecel(ulc_cmd_type_);
  try { ulc_speed_ = std::abs(declare_parameter("ulc_speed", ulc_speed_)); } catch (...) {}
  try { ulc_accel_ = std::abs(declare_parameter("ulc_accel", ulc_accel_)); } catch (...) {}
  try { ulc_decel_ = std::abs(declare_parameter("ulc_decel", ulc_decel_)); } catch (...) {}
  if (ulc_cmd_type_ == UlcCmd::CMD_VELOCITY && !(ulc_speed_ > 0)) {
    ulc_speed_ = ulcDefaultSpeedMax(ulc_cmd_type_);
  }
  if (ulc_cmd_type_ == UlcCmd::CMD_ACCEL && !(ulc_accel_ > 0)) {
    ulc_accel_ = ulcDefaultAccel(ulc_cmd_type_);
  }
  if (ulc_cmd_type_ == UlcCmd::CMD_ACCEL && !(ulc_decel_ > 0)) {
    ulc_decel_ = ulcDefaultDecel(ulc_cmd_type_);
  }

  steer_passthrough_ = declare_parameter("steer_passthrough", steer_passthrough_);
  brake_precharge_ = declare_parameter("brake_precharge", brake_precharge_);
  parking_brake_ = declare_parameter("parking_brake", parking_brake_);
  headlights_ = declare_parameter("headlights", headlights_);
  system_dynamic_ = declare_parameter("system_dynamic", system_dynamic_);

  using std::placeholders::_1;
  sub_joy_ = create_subscription<sensor_msgs::msg::Joy>("/joy", 1, std::bind(&JoystickDemo::recvJoy, this, _1));
  sub_veh_vel_ = create_subscription<VehicleVelocity>("vehicle_velocity", 1, std::bind(&JoystickDemo::recvVehVel, this, _1));

  data_.brake_joy = 0.0;
  data_.gear_cmd = Gear::NONE;
  data_.steering_joy = 0.0;
  data_.steering_mult = false;
  data_.steering_cal = false;
  data_.throttle_joy = 0.0;
  data_.joy_throttle_valid = false;
  data_.joy_brake_valid = false;

  if (enable_ || system_dynamic_) {
    pub_system_ = create_publisher<SystemCmd>("system/cmd", 1);
  }
  if (steer_) {
    pub_steer_ = create_publisher<SteeringCmd>("steering/cmd", 1);
  }
  if (brake_) {
    pub_brake_ = create_publisher<BrakeCmd>("brake/cmd", 1);
  }
  if (thrtl_) {
    pub_thrtl_ = create_publisher<ThrottleCmd>("throttle/cmd", 1);
  }
  if (shift_) {
    pub_gear_ = create_publisher<GearCmd>("gear/cmd", 1);
    sub_gear_ = create_subscription<GearReport>("gear/report", 1, std::bind(&JoystickDemo::recvGear, this, _1));
  }
  if (ulc_) {
    pub_ulc_ = create_publisher<UlcCmd>("ulc/cmd", 1);
  }
  if (misc_) {
    pub_turn_signal_ = create_publisher<TurnSignalCmd>("turn_signal/cmd", 1);
    pub_misc_ = create_publisher<MiscCmd>("misc/cmd", 1);
  }

  // Initilize timestamp to be old (timeout)
  using namespace std::chrono_literals;
  data_.stamp = now() - 1s;
  timer_ = create_wall_timer(20ms, std::bind(&JoystickDemo::cmdCallback, this));
}

void JoystickDemo::cmdCallback() {
  using namespace std::chrono_literals;
  bool startup_finished = ros_clock_.now() - startup_stamp_ > 1s;

  // Detect joy timeouts and reset
  if (now() - data_.stamp > 100ms) {
    data_.joy_throttle_valid = false;
    data_.joy_brake_valid = false;
    last_steering_filt_output_ = 0.0;
    if (!joy_warned_ && startup_finished) {
      joy_warned_ = true;
      RCLCPP_WARN(get_logger(), "Game controller timeout");
    }
    return; // Game controller timeout
  } else {
    if (joy_warned_) {
      joy_warned_ = false;
      RCLCPP_INFO(get_logger(), "Game controller ready");
    }
  }

  // Vehicle velocity
  float velocity = getVehVel();
  constexpr float KPH_TO_MPS = 1 / 3.6;
  if (std::isfinite(velocity)) {
    if (velocity_warned_) {
      velocity_warned_ = false;
      RCLCPP_INFO(get_logger(), "Vehicle velocity ready");
    }
  } else {
    if (!velocity_warned_ && startup_finished) {
      velocity_warned_ = true;
      RCLCPP_WARN(get_logger(), "Waiting for vehicle velocity");
    }
    return; // Invalid vehicle velocity or timeout
  }

  // Steering
  if (steer_) {
    bool lane_keep = steer_control_mode_ == ds_dbw_msgs::msg::SteeringCmd::CONTROL_LANE_KEEP;
    if (std::abs(velocity) > 45 * KPH_TO_MPS && !lane_keep) { // 45 kph
      if (!disallow_steer_cmd_) {
        disallow_steer_cmd_ = true;
        RCLCPP_WARN(get_logger(), "Disabling steering commands due to excessive vehicle velocity");
      }
    } else if (std::abs(velocity) < 10 * KPH_TO_MPS || lane_keep) { // 10 kph
      if (disallow_steer_cmd_) {
        disallow_steer_cmd_ = false;
        RCLCPP_INFO(get_logger(), "Re-enabling steering commands at lower vehicle velocity");
      }
    }
    if (!disallow_steer_cmd_) {
      SteeringCmd msg;
      msg.enable = true;
      msg.ignore = ignore_;
      if (data_.steering_cal) {
        msg.cmd_type = SteeringCmd::CMD_CALIBRATE;
        msg.cmd = 0.0;
      } else {
        msg.cmd_type = steer_cmd_type_;
        msg.cmd_rate  = steer_rate_;
        msg.cmd_accel = steer_accel_;
        msg.control_mode = steer_control_mode_;
        msg.torque_passthrough = steer_passthrough_;
        float steering_joy = data_.steering_joy;
        if (!data_.steering_mult) {
          steering_joy *= 0.5f;
        }
        if (steerLpfCmd(steer_cmd_type_)) {
          constexpr float TAU = 0.1;
          float filtered_steering_cmd = 0.02f / TAU * steering_joy + (1.0f - 0.02f / TAU) * last_steering_filt_output_;
          last_steering_filt_output_ = filtered_steering_cmd;
          msg.cmd = filtered_steering_cmd * steer_max_;
        } else {
          msg.cmd = steering_joy * steer_max_;
        }
      }
      pub_steer_->publish(msg);
    }
  }

  // ULC
  bool ulc_brake = false;
  if (ulc_) {
    UlcCmd msg;
    msg.enable = true;
    msg.cmd_type = ulc_cmd_type_;
    if (ulc_cmd_type_ == UlcCmd::CMD_VELOCITY) {
      msg.cmd = data_.throttle_joy * ulc_speed_;
      msg.limit_accel = ulc_accel_;
      msg.limit_decel = ulc_decel_;
      if (data_.brake_joy > 1e-5f) {
        ulc_brake = true; // Preempt ULC speed command with brake command
      }
    } else if (ulc_cmd_type_ == UlcCmd::CMD_ACCEL) {
      if (data_.brake_joy > 1e-5f) {
        msg.cmd = data_.brake_joy * -ulc_decel_;
      } else {
        msg.cmd = data_.throttle_joy * ulc_accel_;
      }
    }
    pub_ulc_->publish(msg);
  }

  // Brake
  if (brake_ && (!ulc_ || ulc_brake)) {
    BrakeCmd msg;
    msg.enable = true;
    msg.ignore = ignore_;
    msg.cmd_type = brake_cmd_type_;
    if (std::abs(data_.brake_joy) < 1e-5f
     && brake_cmd_type_ >= BrakeCmd::CMD_ACCEL
     && brake_cmd_type_ <= BrakeCmd::CMD_ACCEL_AEB) {
      msg.cmd = BrakeCmd::CMD_ACCEL_PASSIVE;
    } else {
      msg.cmd = data_.brake_joy * (brake_max_ - brake_min_) + brake_min_;
    }
    msg.rate_inc = brake_inc_;
    msg.rate_dec = brake_dec_;
    msg.precharge_aeb = brake_precharge_ && data_.brake_precharge;
    pub_brake_->publish(msg);
  }

  // Throttle
  if (thrtl_ && (!ulc_ || ulc_brake)) {
    ThrottleCmd msg;
    msg.enable = true;
    msg.ignore = ignore_;
    msg.cmd_type = thrtl_cmd_type_;
    msg.cmd = ulc_brake ? 0 : data_.throttle_joy * (thrtl_max_ - thrtl_min_) + thrtl_min_;
    msg.rate_inc = thrtl_inc_;
    msg.rate_dec = thrtl_dec_;
    pub_thrtl_->publish(msg);
  }

  // Gear
  if (shift_) {
    if (data_.gear_cmd != Gear::NONE) {
      uint8_t gear = getGear();
      if (gear != Gear::NONE) {
        GearCmd msg;
        msg.cmd.value = data_.gear_cmd;
        switch (msg.cmd.value) {
          case Gear::PARK:
            if (gear == Gear::PARK || std::abs(velocity) < 10 * KPH_TO_MPS) {
              pub_gear_->publish(msg);
            } else {
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2e3, "Not sending gear command park: Excessive vehicle velocity");
            }
            break;
          case Gear::REVERSE:
            if (gear == Gear::REVERSE || velocity < 10 * KPH_TO_MPS) {
              pub_gear_->publish(msg);
            } else {
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2e3, "Not sending gear command reverse: Excessive vehicle velocity");
            }
            break;
          case Gear::NEUTRAL:
            pub_gear_->publish(msg);
            break;
          case Gear::DRIVE:
          case Gear::LOW:
          case Gear::SPORT:
          case Gear::MANUAL:
            if (gear == Gear::DRIVE || gear == Gear::LOW || gear == Gear::SPORT || gear == Gear::MANUAL || velocity > -10 * KPH_TO_MPS) {
              pub_gear_->publish(msg);
            } else {
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2e3, "Not sending gear command drive: Excessive vehicle velocity");
            }
            break;
          default:
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2e3, "Not sending unknown gear command: %u", msg.cmd.value);
            break;
        }
      }
    }
  }

  // Turn signal
  if (misc_) {
    TurnSignalCmd msg_turn_signal;
    msg_turn_signal.cmd.value = data_.turn_signal_cmd;
    pub_turn_signal_->publish(msg_turn_signal);

    MiscCmd msg_misc;
    msg_misc.turn_signal.value = data_.turn_signal_cmd;
    msg_misc.parking_brake.value = parking_brake_ ? data_.parking_brake : 0;
    msg_misc.headlight_low.value = 0;
    msg_misc.headlight_high.value = headlights_ && data_.headlight_high ? Bool::TRUE : Bool::UNKNOWN;
    msg_misc.door_select.value = 0;
    msg_misc.door_cmd.value = 0;
    msg_misc.blackout.value = 0;
    msg_misc.infrared.value = 0;
    pub_misc_->publish(msg_misc);
  }
}

void JoystickDemo::recvJoy(const sensor_msgs::msg::Joy::ConstSharedPtr msg) {
  // Check for expected sizes
  if (msg->axes.size() != (size_t)AXIS_COUNT_X && msg->buttons.size() != (size_t)BTN_COUNT_X) {
    if (msg->axes.size() == (size_t)AXIS_COUNT_D && msg->buttons.size() == (size_t)BTN_COUNT_D) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2e3,
          "Detected Logitech Gamepad F310 in DirectInput (D) mode. Please select (X) with the switch on "
          "the back to select XInput mode.");
    }
    if (msg->axes.size() != (size_t)AXIS_COUNT_X) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2e3, "Expected %zu joy axis count, received %zu",
                            (size_t)AXIS_COUNT_X, msg->axes.size());
    }
    if (msg->buttons.size() != (size_t)BTN_COUNT_X) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2e3, "Expected %zu joy button count, received %zu",
                            (size_t)BTN_COUNT_X, msg->buttons.size());
    }
    return;
  }

  // Handle joystick startup
  if (msg->axes[AXIS_THROTTLE] != 0.0) {
    data_.joy_throttle_valid = true;
  }
  if (msg->axes[AXIS_BRAKE] != 0.0) {
    data_.joy_brake_valid = true;
  }

  // Throttle
  if (data_.joy_throttle_valid) {
    data_.throttle_joy = 0.5 - 0.5 * msg->axes[AXIS_THROTTLE];
  }

  // Brake
  if (data_.joy_brake_valid) {
    data_.brake_joy = 0.5 - 0.5 * msg->axes[AXIS_BRAKE];
  }
  if (msg->axes[AXIS_BRAKE_PRECHARGE] < -0.5) {
    data_.brake_precharge = BrakeCmd::PRECHARGE_LEVEL_2;
  } else {
    data_.brake_precharge = BrakeCmd::PRECHARGE_NONE;
  }

  // Gear
  if (msg->buttons[BTN_PARK]) {
    data_.gear_cmd = Gear::PARK;
  } else if (msg->buttons[BTN_REVERSE]) {
    data_.gear_cmd = Gear::REVERSE;
  } else if (msg->buttons[BTN_DRIVE]) {
    data_.gear_cmd = Gear::DRIVE;
  } else if (msg->buttons[BTN_NEUTRAL]) {
    data_.gear_cmd = Gear::NEUTRAL;
  } else {
    data_.gear_cmd = Gear::NONE;
  }

  // Steering
  if(std::abs(msg->axes[AXIS_STEER_1]) > std::abs(msg->axes[AXIS_STEER_2])) {
    data_.steering_joy = msg->axes[AXIS_STEER_1];
  } else {
    data_.steering_joy = msg->axes[AXIS_STEER_2];
  }
  data_.steering_mult = msg->buttons[BTN_STEER_MULT_1] || msg->buttons[BTN_STEER_MULT_2];
  data_.steering_cal = msg->buttons[BTN_STEER_MULT_1] && msg->buttons[BTN_STEER_MULT_2];

  // Turn signal and hazards
  if (msg->axes[AXIS_TURN_SIG] != joy_.axes[AXIS_TURN_SIG]) {
    if (std::abs(msg->axes[AXIS_HAZARDS]) < 0.5) {
      if (msg->axes[AXIS_TURN_SIG] > 0.5) {
        if (data_.turn_signal_cmd != TurnSignal::LEFT) {
          data_.turn_signal_cmd = TurnSignal::LEFT;
        } else  {
          data_.turn_signal_cmd = TurnSignal::NONE;
        }
      } else if (msg->axes[AXIS_TURN_SIG] < -0.5) {
        if (data_.turn_signal_cmd != TurnSignal::RIGHT) {
          data_.turn_signal_cmd = TurnSignal::RIGHT;
        } else  {
          data_.turn_signal_cmd = TurnSignal::NONE;
        }
      }
    }
  }
  if (msg->axes[AXIS_HAZARDS] != joy_.axes[AXIS_HAZARDS]) {
    if (std::abs(msg->axes[AXIS_TURN_SIG]) < 0.5) {
      if (msg->axes[AXIS_HAZARDS] > 0.5) {
        if (data_.turn_signal_cmd != TurnSignal::HAZARD) {
          data_.turn_signal_cmd = TurnSignal::HAZARD;
        } else  {
          data_.turn_signal_cmd = TurnSignal::NONE;
        }
      }
    }
  }

  // Parking brake
  if (msg->axes[AXIS_PARKING_BRAKE] > 0.5) {
    data_.parking_brake = PrkBrkCmd::OFF;
  } else if (msg->axes[AXIS_PARKING_BRAKE] < -0.5) {
    data_.parking_brake = PrkBrkCmd::ON;
  } else {
    data_.parking_brake = PrkBrkCmd::NONE;
  }

  // Headlight high-beams
  if (msg->axes[AXIS_HEADLIGHTS_HIGH] < -0.5) {
    data_.headlight_high = true;
  } else {
    data_.headlight_high = false;
  }

  // Dynamic mode changes
  if (system_dynamic_) {
    if (msg->axes[AXIS_SYSTEM_DYNAMIC] > 0.5) {
      pub_system_->publish(SystemCmd().set__cmd(SystemCmd::CMD_DYNAMIC_ALL_OR_NONE));
    } else if (msg->axes[AXIS_SYSTEM_DYNAMIC] < -0.5) {
      pub_system_->publish(SystemCmd().set__cmd(SystemCmd::CMD_DYNAMIC_PARTIAL));
    }
  }

  // Optional enable and disable buttons
  if (enable_) {
    if (msg->buttons[BTN_ENABLE]) {
      pub_system_->publish(SystemCmd().set__cmd(SystemCmd::CMD_ENABLE));
    }
    if (msg->buttons[BTN_DISABLE]) {
      pub_system_->publish(SystemCmd().set__cmd(SystemCmd::CMD_DISABLE));
    }
  }

  data_.stamp = now();
  joy_ = *msg;
}

void JoystickDemo::recvGear(const GearReport::ConstSharedPtr msg) {
  msg_gear_ = *msg;
  msg_gear_stamp_ = ros_clock_.now();
}

void JoystickDemo::recvVehVel(const VehicleVelocity::ConstSharedPtr msg) {
  veh_vel_ = *msg;
  veh_vel_stamp_ = ros_clock_.now();
}

} // namespace ds_dbw_joystick_demo

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(ds_dbw_joystick_demo::JoystickDemo)
