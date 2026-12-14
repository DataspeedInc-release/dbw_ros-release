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
#pragma once

#include <rclcpp/rclcpp.hpp>

// ROS messages
#include <can_msgs/msg/frame.hpp>
#include <dataspeed_can_msg_filters/ApproximateTime.hpp>
#include <ds_dbw_msgs/msg/steering_cmd.hpp>
#include <ds_dbw_msgs/msg/steering_diagnostics.hpp>
#include <ds_dbw_msgs/msg/steering_report.hpp>
#include <ds_dbw_msgs/msg/brake_cmd.hpp>
#include <ds_dbw_msgs/msg/brake_diagnostics.hpp>
#include <ds_dbw_msgs/msg/brake_report.hpp>
#include <ds_dbw_msgs/msg/throttle_cmd.hpp>
#include <ds_dbw_msgs/msg/throttle_diagnostics.hpp>
#include <ds_dbw_msgs/msg/throttle_report.hpp>
#include <ds_dbw_msgs/msg/gear_cmd.hpp>
#include <ds_dbw_msgs/msg/gear_diagnostics.hpp>
#include <ds_dbw_msgs/msg/gear_report.hpp>
#include <ds_dbw_msgs/msg/monitor_cmd.hpp>
#include <ds_dbw_msgs/msg/monitor_report.hpp>
#include <ds_dbw_msgs/msg/monitor_throttle.hpp>
#include <ds_dbw_msgs/msg/monitor_steer_rate_debug.hpp>
#include <ds_dbw_msgs/msg/system_cmd.hpp>
#include <ds_dbw_msgs/msg/system_report.hpp>
#include <ds_dbw_msgs/msg/vehicle_velocity.hpp>
#include <ds_dbw_msgs/msg/throttle_info.hpp>
#include <ds_dbw_msgs/msg/throttle_offset.hpp>
#include <ds_dbw_msgs/msg/brake_info.hpp>
#include <ds_dbw_msgs/msg/brake_dual.hpp>
#include <ds_dbw_msgs/msg/brake_air.hpp>
#include <ds_dbw_msgs/msg/propulsion_info.hpp>
#include <ds_dbw_msgs/msg/steering_info.hpp>
#include <ds_dbw_msgs/msg/steering_torque_out.hpp>
#include <ds_dbw_msgs/msg/steering_offset.hpp>
#include <ds_dbw_msgs/msg/steer_ford_lmc2.hpp>
#include <ds_dbw_msgs/msg/steer_ford_lad1.hpp>
#include <ds_dbw_msgs/msg/steer_ford_lad3.hpp>
#include <ds_dbw_msgs/msg/ulc_cmd.hpp>
#include <ds_dbw_msgs/msg/ulc_report.hpp>
#include <ds_dbw_msgs/msg/remote_report.hpp>
#include <ds_dbw_msgs/msg/wheel_speeds.hpp>
#include <ds_dbw_msgs/msg/wheel_positions.hpp>
#include <ds_dbw_msgs/msg/turn_signal_cmd.hpp>
#include <ds_dbw_msgs/msg/turn_signal_report.hpp>
#include <ds_dbw_msgs/msg/drive_mode_cmd.hpp>
#include <ds_dbw_msgs/msg/drive_mode_report.hpp>
#include <ds_dbw_msgs/msg/misc_cmd.hpp>
#include <ds_dbw_msgs/msg/misc_report.hpp>
#include <ds_dbw_msgs/msg/gpio_cmd.hpp>
#include <ds_dbw_msgs/msg/gpio_report.hpp>
#include <ds_dbw_msgs/msg/driver_assist.hpp>
#include <ds_dbw_msgs/msg/battery.hpp>
#include <ds_dbw_msgs/msg/battery_traction.hpp>
#include <ds_dbw_msgs/msg/eye_tracker.hpp>
#include <ds_dbw_msgs/msg/tire_pressures.hpp>
#include <ds_dbw_msgs/msg/fuel_level.hpp>
#include <ds_dbw_msgs/msg/traffic_sign_info.hpp>
#include <ds_dbw_msgs/msg/ecu_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/time_reference.hpp>
#include <std_msgs/msg/empty.hpp>

// The following messages are deprecated
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

// CAN messages
#include <ds_dbw_can/dispatch.hpp>

// CAN message validation
#include <ds_dbw_can/CanMsgRecv.hpp>

// Platform and module version map
#include <ds_dbw_can/PlatformMap.hpp>

// SocketCAN interface
#include "CanSocket.hpp"

namespace ds_dbw_can {

class DbwNode : public rclcpp::Node {
public:
  DbwNode(const rclcpp::NodeOptions& options);

private:
  void timerCallback();
  void socketcanTimerCallback();
  void recvEnable(const std_msgs::msg::Empty::ConstSharedPtr);
  void recvDisable(const std_msgs::msg::Empty::ConstSharedPtr);
  void recvCAN(const can_msgs::msg::Frame::ConstSharedPtr);
  void recvCanImu(const std::vector<can_msgs::msg::Frame::ConstSharedPtr>& msgs);
  void recvCanMisc(const std::vector<can_msgs::msg::Frame::ConstSharedPtr>& msgs);
  void recvSystemCmdEnum(const MsgSystemCmd::Cmd cmd);
  void recvSystemCmd(const ds_dbw_msgs::msg::SystemCmd::ConstSharedPtr msg);
  void recvSteeringCmd(const ds_dbw_msgs::msg::SteeringCmd::ConstSharedPtr msg);
  void recvSteerFordLmc2Cmd(const ds_dbw_msgs::msg::SteerFordLmc2::ConstSharedPtr msg);
  void recvSteerFordLad1Cmd(const ds_dbw_msgs::msg::SteerFordLad1::ConstSharedPtr msg);
  void recvBrakeCmd(const ds_dbw_msgs::msg::BrakeCmd::ConstSharedPtr msg);
  void recvThrottleCmd(const ds_dbw_msgs::msg::ThrottleCmd::ConstSharedPtr msg);
  void recvGearCmd(const ds_dbw_msgs::msg::GearCmd::ConstSharedPtr msg);
  void recvTurnSignalCmd(const ds_dbw_msgs::msg::TurnSignalCmd::ConstSharedPtr msg);
  void recvDriveModeCmd(const ds_dbw_msgs::msg::DriveModeCmd::ConstSharedPtr msg);
  void recvMiscCmd(const ds_dbw_msgs::msg::MiscCmd::ConstSharedPtr msg);
  void recvGpioGatewayCmd(const ds_dbw_msgs::msg::GpioCmd::ConstSharedPtr msg);
  void recvGpioShiftCmd(const ds_dbw_msgs::msg::GpioCmd::ConstSharedPtr msg);
  void recvGpioMiscCmd(const ds_dbw_msgs::msg::GpioCmd::ConstSharedPtr msg);
  void recvUlcCmd(const ds_dbw_msgs::msg::UlcCmd::ConstSharedPtr msg);
  void recvMonitorCmd(const ds_dbw_msgs::msg::MonitorCmd::ConstSharedPtr msg);
  void recvSteeringCalibrate(const std_msgs::msg::Empty::ConstSharedPtr msg);

  // Transmitted CAN messages
  MsgSteerCmdUsr     msg_steer_cmd_ = {};
  MsgBrakeCmdUsr     msg_brake_cmd_ = {};
  MsgThrtlCmdUsr     msg_thrtl_cmd_ = {};
  MsgGearCmdUsr      msg_gear_cmd_ = {};
  MsgMonitorCmd      msg_monitor_cmd_ = {};
  MsgSystemCmd       msg_system_cmd_ = {};
  MsgUlcCmd          msg_ulc_cmd_ = {};
  MsgUlcCfg          msg_ulc_cfg_ = {};
  MsgTurnSignalCmd   msg_turn_signal_cmd_ = {};
  MsgDriveModeCmd    msg_drive_mode_cmd_ = {};
  MsgMiscCmd         msg_misc_cmd_ = {};
  MsgGpioGatewayCmd  msg_gpio_gateway_cmd_ = {};
  MsgGpioShiftCmd    msg_gpio_shift_cmd_ = {};
  MsgGpioMiscCmd     msg_gpio_misc_cmd_ = {};

  // Received CAN messages (with validation)
  CanMsgRecvCrcRc<MsgSteerReport1>     msg_steer_rpt_1_;
  CanMsgRecvCrcRc<MsgSteerReport2>     msg_steer_rpt_2_;
  CanMsgRecvCrc  <MsgSteerReport3>     msg_steer_rpt_3_;
  CanMsgRecvCrcRc<MsgBrakeReport1>     msg_brake_rpt_1_;
  CanMsgRecvCrcRc<MsgBrakeReport2>     msg_brake_rpt_2_;
  CanMsgRecvCrc  <MsgBrakeReport3>     msg_brake_rpt_3_;
  CanMsgRecvCrcRc<MsgThrtlReport1>     msg_thrtl_rpt_1_;
  CanMsgRecvCrcRc<MsgThrtlReport2>     msg_thrtl_rpt_2_;
  CanMsgRecvCrc  <MsgThrtlReport3>     msg_thrtl_rpt_3_;
  CanMsgRecvCrcRc<MsgGearReport1>      msg_gear_rpt_1_;
  CanMsgRecvCrcRc<MsgGearReport2>      msg_gear_rpt_2_;
  CanMsgRecvCrc  <MsgGearReport3>      msg_gear_rpt_3_;
  CanMsgRecvCrcRc<MsgMonitorReport1>   msg_monitor_rpt_1_;
  CanMsgRecvCrcRc<MsgMonitorReport2>   msg_monitor_rpt_2_;
  CanMsgRecvCrcRc<MsgMonitorReport3>   msg_monitor_rpt_3_;
  CanMsgRecvCrcRc<MsgMonitorThrtl>     msg_monitor_thrtl_;
  CanMsgRecvCrcRc<MsgMonitorSteerRateDebug> msg_monitor_steer_rate_debug_;
  CanMsgRecvCrcRc<MsgSystemReport>     msg_system_rpt_;
  CanMsgRecvCrcRc<MsgVehicleVelocity>  msg_veh_vel_;
  CanMsgRecvCrcRc<MsgThrtlInfo>        msg_thrtl_info_;
  CanMsgRecvCrcRc<MsgThrtlOffset>      msg_thrtl_offset_;
  CanMsgRecvCrcRc<MsgBrakeInfo>        msg_brake_info_;
  CanMsgRecvCrcRc<MsgBrakeDual>        msg_brake_dual_;
  CanMsgRecvCrcRc<MsgBrakeAir>         msg_brake_air_;
  CanMsgRecvCrcRc<MsgPropulsionInfo>   msg_propulsion_info_;
  CanMsgRecvCrcRc<MsgSteerInfo>        msg_steer_info_;
  CanMsgRecvCrcRc<MsgSteerTorqueOut>   msg_steer_torque_out_;
  CanMsgRecvCrcRc<MsgSteerAngleSensor> msg_steer_angle_sensor_;
  CanMsgRecvCrcRc<MsgSteerOffset>      msg_steer_offset_;
  CanMsgRecv     <MsgSteerFordLmc2Oem> msg_steer_ford_lmc2_oem_;
  CanMsgRecv     <MsgSteerFordLad1Oem> msg_steer_ford_lad1_oem_;
  CanMsgRecv     <MsgSteerFordLad3>    msg_steer_ford_lad3_;
  CanMsgRecvCrcRc<MsgRemoteReport>     msg_remote_rpt_;
  CanMsgRecvCrcRc<MsgRemoteReportLegacy> msg_remote_rpt_legacy_;
  CanMsgRecvCrcRc<MsgUlcReport>        msg_ulc_rpt_;
  CanMsgRecvCrcRc<MsgAccel>            msg_accel_;
  CanMsgRecvCrcRc<MsgGyro>             msg_gyro_;
  CanMsgRecv     <MsgWheelSpeedRad>    msg_wheel_speed_rad_;
  CanMsgRecv     <MsgWheelSpeedKph>    msg_wheel_speed_kph_;
  CanMsgRecv     <MsgWheelPosition>    msg_wheel_position_;
  CanMsgRecvCrcRc<MsgTurnSignalReport> msg_turn_signal_rpt_;
  CanMsgRecvCrcRc<MsgDriveModeReport1> msg_drive_mode_rpt_1_;
  CanMsgRecvCrcRc<MsgDriveModeReport2> msg_drive_mode_rpt_2_;
  CanMsgRecvCrcRc<MsgMiscReport1>      msg_misc_rpt_1_;
  CanMsgRecvCrcRc<MsgMiscReport2>      msg_misc_rpt_2_;
  CanMsgRecvCrcRc<MsgMiscReport3>      msg_misc_rpt_3_;
  CanMsgRecvCrcRc<MsgGpioGatewayReport> msg_gpio_gateway_rpt_;
  CanMsgRecvCrcRc<MsgGpioShiftReport>  msg_gpio_shift_rpt_;
  CanMsgRecvCrcRc<MsgGpioMiscReport>   msg_gpio_misc_rpt_;
  CanMsgRecvCrcRc<MsgDriverAssist>     msg_driver_assist_;
  CanMsgRecvCrcRc<MsgBattery>          msg_battery_;
  CanMsgRecvCrcRc<MsgBatteryTraction>  msg_battery_traction_;
  CanMsgRecvCrcRc<MsgEyeTracker>       msg_eye_tracker_;
  CanMsgRecv     <MsgTirePressure>     msg_tire_pressure_;
  CanMsgRecvCrcRc<MsgFuelLevel>        msg_fuel_level_;
  CanMsgRecvCrcRc<MsgTrafficSignInfo>  msg_traffic_sign_info_;
  CanMsgRecvCrc  <MsgGpsLatLong>       msg_gps_lat_long_;
  CanMsgRecvCrc  <MsgGpsAltitude>      msg_gps_altitude_;
  CanMsgRecvCrc  <MsgGpsTime>          msg_gps_time_;
  CanMsgRecv     <MsgSteerParamHash>   msg_steer_param_hash_;
  CanMsgRecv     <MsgBrakeParamHash>   msg_brake_param_hash_;
  CanMsgRecv     <MsgThrtlParamHash>   msg_thrtl_param_hash_;
  CanMsgRecv     <MsgGearParamHash>    msg_gear_param_hash_;
  CanMsgRecv     <MsgSystemParamHash>  msg_system_param_hash_;

  // Clock for received message timestamps
  using Stamp = std_msgs::msg::Header::_stamp_type;
  rclcpp::Clock ros_clock_ = rclcpp::Clock(RCL_ROS_TIME);

  // Rate limited commands
  rclcpp::Time msg_ulc_cfg_stamp_;

  // Detect if mode sync is managed by firmware
  bool modeSyncFull(Stamp stamp) const { // Managed by firmware
    return msg_system_rpt_.valid(stamp)
        && msg_system_rpt_.msg().system_sync_mode >= SystemSyncMode::AllOrNone;
  }
  bool modeSyncNone(Stamp stamp) const { // Managed here
    return !modeSyncFull(stamp);
  }
  bool modeSyncDynamic(Stamp stamp) const {
    return msg_system_rpt_.valid(stamp)
        && msg_system_rpt_.msg().system_sync_mode >= SystemSyncMode::Dynamic
        && msg_system_rpt_.msg().system_sync_mode <= SystemSyncMode::DynamicWithBtn;
  }
  const char * strSyncMode(Stamp stamp) const {
    if (msg_system_rpt_.valid(stamp)) {
      return systemSyncModeToString(msg_system_rpt_.msg().system_sync_mode);
    }
    return "";
  }

  // With firmware mode sync
  bool msg_steer_cmd_clear_ = false; // Set clear flag in steer cmd one time
  bool msg_brake_cmd_clear_ = false; // Set clear flag in brake cmd one time
  bool msg_thrtl_cmd_clear_ = false; // Set clear flag in thrtl cmd one time
  bool msg_ulc_cmd_clear_ = false;   // Set clear flag in ulc cmd one time
  bool msg_system_cmd_enable_ = false; // Send system cmd with enable one time

  // Without firmware mode sync (manage mode here)
  bool enable_ = false;
  bool fault(Stamp stamp) const {
    return (msg_steer_rpt_1_.valid(stamp) && msg_steer_rpt_1_.msg().fault && !msg_steer_rpt_1_.msg().timeout)
        || (msg_brake_rpt_1_.valid(stamp) && msg_brake_rpt_1_.msg().fault && !msg_brake_rpt_1_.msg().timeout)
        || (msg_thrtl_rpt_1_.valid(stamp) && msg_thrtl_rpt_1_.msg().fault && !msg_thrtl_rpt_1_.msg().timeout)
        || (msg_gear_rpt_1_.valid(stamp)  && msg_gear_rpt_1_.msg().fault);
  }
  bool overrideActive(Stamp stamp) const {
    return (msg_steer_rpt_1_.valid(stamp) && msg_steer_rpt_1_.msg().override_active && !msg_steer_rpt_1_.msg().timeout)
        || (msg_brake_rpt_1_.valid(stamp) && msg_brake_rpt_1_.msg().override_active && !msg_brake_rpt_1_.msg().timeout)
        || (msg_thrtl_rpt_1_.valid(stamp) && msg_thrtl_rpt_1_.msg().override_active && !msg_thrtl_rpt_1_.msg().timeout)
        || (msg_gear_rpt_1_.valid(stamp)  && msg_gear_rpt_1_.msg().override_active);
  }
  bool overrideOther(Stamp stamp) const {
    return (msg_steer_rpt_1_.valid(stamp) && msg_steer_rpt_1_.msg().override_other && !msg_steer_rpt_1_.msg().timeout)
        || (msg_brake_rpt_1_.valid(stamp) && msg_brake_rpt_1_.msg().override_other && !msg_brake_rpt_1_.msg().timeout)
        || (msg_thrtl_rpt_1_.valid(stamp) && msg_thrtl_rpt_1_.msg().override_other && !msg_thrtl_rpt_1_.msg().timeout);
  }
  bool overrideLatched(Stamp stamp) const {
    return (msg_steer_rpt_1_.valid(stamp) && msg_steer_rpt_1_.msg().override_latched && !msg_steer_rpt_1_.msg().timeout)
        || (msg_brake_rpt_1_.valid(stamp) && msg_brake_rpt_1_.msg().override_latched && !msg_brake_rpt_1_.msg().timeout)
        || (msg_thrtl_rpt_1_.valid(stamp) && msg_thrtl_rpt_1_.msg().override_latched && !msg_thrtl_rpt_1_.msg().timeout);
  }
  bool override(Stamp stamp) const {
    return overrideActive(stamp)
        || overrideOther(stamp)
        || overrideLatched(stamp);
  }
  void enableSystem();
  void disableSystem();

  // Enabled status
  bool prev_enable_ = true;
  bool enabled(Stamp stamp) const {
    if (modeSyncNone(stamp)) {
      return enable_ && (!system_faults_ || !fault(stamp))
                     && (!system_overrides_ || !override(stamp));
    } else {
      return msg_system_rpt_.valid(stamp)
          && msg_system_rpt_.msg().state == MsgSystemReport::State::Active;
    }
  }
  bool publishDbwEnabled(bool force = false);

  // Warning message helpers
  static constexpr const char * WARN_CMD_TXT = "Another node on the CAN bus is commanding the vehicle!!! Subsystem: %s, Id: 0x%03X";
  MsgGearReport1::Reject gear_reject_ = MsgGearReport1::Reject::None;
  void warnRejectGear(MsgGearReport1::Reject reject);
  void warnBadCrcRc(bool bad_crc, bool bad_rc, const char *name);

  // Timeout warnings
  template <typename Cmd, typename Rpt>
  class WarnTimeout {
  public:
    WarnTimeout(const rclcpp::Node &node, const char *name) : node_(node), name_(name) {}
    void recv(const Rpt &msg) {
      if (enabled_ && !msg.enabled
      && !timeout_ &&  msg.timeout) {
        RCLCPP_WARN(node_.get_logger(), "%s subsystem disabled after %zums command timeout", name_, Cmd::TIMEOUT_MS);
      }
      enabled_ = msg.enabled;
      timeout_ = msg.timeout;
    }
  private:
    const rclcpp::Node &node_;
    const char * const name_;
    bool enabled_ = false;
    bool timeout_ = false;
  };
  WarnTimeout<MsgSteerCmd, MsgSteerReport1> warn_timeout_steer_{*this, "Steering"};
  WarnTimeout<MsgBrakeCmd, MsgBrakeReport1> warn_timeout_brake_{*this, "Brake"};
  WarnTimeout<MsgThrtlCmd, MsgThrtlReport1> warn_timeout_thrtl_{*this, "Throttle"};

  // Legacy mesages
  enum class LegacyType : int {
    None = 0,
    Legacy,
    Modern,
  };
  LegacyType legacy_steer_rpt_1_ = LegacyType::None;
  LegacyType legacy_steer_offset_ = LegacyType::None;

  // Other oneshot warnings and prints
  bool validate_cmd_crc_rc_warned_ = false;
  bool ulc_preempt_warned_ = false;
  bool system_sync_mode_printed_ = false;
  bool remote_control_mode_printed_ = false;
  bool remote_control_printed_ = false;
  bool external_braking_printed_ = false;
  bool comms_loss_braking_printed_ = false;

  // Param hashes
  struct {
    uint32_t steer = 0;
    uint32_t brake = 0;
    uint32_t thrtl = 0;
    uint32_t gear = 0;
    uint32_t system = 0;
  } param_hash_;

  // ECU Info
  struct {
    std::map<uint16_t, ds_dbw_msgs::msg::EcuInfo> msg;
    std::map<Module, uint32_t> app_sig;
    std::map<Module, uint32_t> cfg_hash;
    std::map<Module, std::array<uint8_t,6>> mac;
    std::map<Module, std::string> ldate; // License date
    std::map<Module, std::string> ldate_recv;
    std::map<Module, std::string> bdate; // Build date
    std::map<Module, std::string> bdate_recv;
    std::map<Module, uint32_t> datetime;
    std::string vin;
    std::string vin_recv;
    unsigned int model_year = 0;
  } ecu_info_;

  // Firmware Versions
  ds_dbw_can::PlatformMap firmware_;

  // Frame ID
  std::string frame_id_ = "base_footprint";

  // System sync implementation (when not implemented in DBW with SystemSyncMode=None)
  bool system_faults_ = true;
  bool system_overrides_ = true;

  // Use system enable/disable buttons
  bool buttons_ = true;

  // Warning print options
  bool warn_crc_ = true;
  bool warn_cmds_ = true;
  bool warn_unknown_ = true;

  // Print faults in monitor reports
  bool monitor_prints_ = true;

  // Subscribed topics
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_enable_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_disable_;
  rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr sub_can_;
  rclcpp::Subscription<ds_dbw_msgs::msg::SystemCmd>::SharedPtr sub_system_;
  rclcpp::Subscription<ds_dbw_msgs::msg::SteeringCmd>::SharedPtr sub_steer_;
  rclcpp::Subscription<ds_dbw_msgs::msg::SteerFordLmc2>::SharedPtr sub_steer_ford_lmc2_;
  rclcpp::Subscription<ds_dbw_msgs::msg::SteerFordLad1>::SharedPtr sub_steer_ford_lad1_;
  rclcpp::Subscription<ds_dbw_msgs::msg::BrakeCmd>::SharedPtr sub_brake_;
  rclcpp::Subscription<ds_dbw_msgs::msg::ThrottleCmd>::SharedPtr sub_thrtl_;
  rclcpp::Subscription<ds_dbw_msgs::msg::GearCmd>::SharedPtr sub_gear_;
  rclcpp::Subscription<ds_dbw_msgs::msg::TurnSignalCmd>::SharedPtr sub_turn_signal_;
  rclcpp::Subscription<ds_dbw_msgs::msg::MiscCmd>::SharedPtr sub_misc_;
  rclcpp::Subscription<ds_dbw_msgs::msg::GpioCmd>::SharedPtr sub_gpio_gateway_;
  rclcpp::Subscription<ds_dbw_msgs::msg::GpioCmd>::SharedPtr sub_gpio_shift_;
  rclcpp::Subscription<ds_dbw_msgs::msg::GpioCmd>::SharedPtr sub_gpio_misc_;
  rclcpp::Subscription<ds_dbw_msgs::msg::DriveModeCmd>::SharedPtr sub_drive_mode_;
  rclcpp::Subscription<ds_dbw_msgs::msg::UlcCmd>::SharedPtr sub_ulc_;
  rclcpp::Subscription<ds_dbw_msgs::msg::MonitorCmd>::SharedPtr sub_monitor_cmd_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_calibrate_steering_;

  // Published topics
  rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr pub_can_;
  rclcpp::Publisher<ds_dbw_msgs::msg::SteeringReport>::SharedPtr pub_steer_rpt_;
  rclcpp::Publisher<ds_dbw_msgs::msg::SteeringDiagnostics>::SharedPtr pub_steer_diag_;
  rclcpp::Publisher<ds_dbw_msgs::msg::BrakeReport>::SharedPtr pub_brake_rpt_;
  rclcpp::Publisher<ds_dbw_msgs::msg::BrakeDiagnostics>::SharedPtr pub_brake_diag_;
  rclcpp::Publisher<ds_dbw_msgs::msg::ThrottleReport>::SharedPtr pub_thrtl_rpt_;
  rclcpp::Publisher<ds_dbw_msgs::msg::ThrottleDiagnostics>::SharedPtr pub_thrtl_diag_;
  rclcpp::Publisher<ds_dbw_msgs::msg::GearReport>::SharedPtr pub_gear_rpt_;
  rclcpp::Publisher<ds_dbw_msgs::msg::GearDiagnostics>::SharedPtr pub_gear_diag_;
  rclcpp::Publisher<ds_dbw_msgs::msg::MonitorReport>::SharedPtr pub_monitor_rpt_;
  rclcpp::Publisher<ds_dbw_msgs::msg::MonitorThrottle>::SharedPtr pub_monitor_thrtl_;
  rclcpp::Publisher<ds_dbw_msgs::msg::MonitorSteerRateDebug>::SharedPtr pub_monitor_steer_rate_debug_;
  rclcpp::Publisher<ds_dbw_msgs::msg::SystemReport>::SharedPtr pub_system_rpt_;
  rclcpp::Publisher<ds_dbw_msgs::msg::VehicleVelocity>::SharedPtr pub_veh_vel_;
  rclcpp::Publisher<ds_dbw_msgs::msg::ThrottleInfo>::SharedPtr pub_thrtl_info_;
  rclcpp::Publisher<ds_dbw_msgs::msg::ThrottleOffset>::SharedPtr pub_thrtl_offset_;
  rclcpp::Publisher<ds_dbw_msgs::msg::BrakeInfo>::SharedPtr pub_brake_info_;
  rclcpp::Publisher<ds_dbw_msgs::msg::BrakeDual>::SharedPtr pub_brake_dual_;
  rclcpp::Publisher<ds_dbw_msgs::msg::BrakeAir>::SharedPtr pub_brake_air_;
  rclcpp::Publisher<ds_dbw_msgs::msg::PropulsionInfo>::SharedPtr pub_propulsion_info_;
  rclcpp::Publisher<ds_dbw_msgs::msg::SteeringInfo>::SharedPtr pub_steer_info_;
  rclcpp::Publisher<ds_dbw_msgs::msg::SteeringTorqueOut>::SharedPtr pub_steer_torque_out_;
  rclcpp::Publisher<ds_dbw_msgs::msg::SteeringOffset>::SharedPtr pub_steer_offset_;
  rclcpp::Publisher<ds_dbw_msgs::msg::SteerFordLmc2>::SharedPtr pub_steer_ford_lmc2_;
  rclcpp::Publisher<ds_dbw_msgs::msg::SteerFordLad1>::SharedPtr pub_steer_ford_lad1_;
  rclcpp::Publisher<ds_dbw_msgs::msg::SteerFordLad3>::SharedPtr pub_steer_ford_lad3_;
  rclcpp::Publisher<ds_dbw_msgs::msg::RemoteReport>::SharedPtr pub_remote_rpt_;
  rclcpp::Publisher<ds_dbw_msgs::msg::UlcReport>::SharedPtr pub_ulc_;
  rclcpp::Publisher<ds_dbw_msgs::msg::WheelSpeeds>::SharedPtr pub_wheel_speeds_;
  rclcpp::Publisher<ds_dbw_msgs::msg::WheelPositions>::SharedPtr pub_wheel_positions_;
  rclcpp::Publisher<ds_dbw_msgs::msg::TurnSignalReport>::SharedPtr pub_turn_signal_;
  rclcpp::Publisher<ds_dbw_msgs::msg::MiscReport>::SharedPtr pub_misc_;
  rclcpp::Publisher<ds_dbw_msgs::msg::GpioReport>::SharedPtr pub_gpio_gateway_;
  rclcpp::Publisher<ds_dbw_msgs::msg::GpioReport>::SharedPtr pub_gpio_shift_;
  rclcpp::Publisher<ds_dbw_msgs::msg::GpioReport>::SharedPtr pub_gpio_misc_;
  rclcpp::Publisher<ds_dbw_msgs::msg::DriveModeReport>::SharedPtr pub_drive_mode_;
  rclcpp::Publisher<ds_dbw_msgs::msg::DriverAssist>::SharedPtr pub_driver_assist_;
  rclcpp::Publisher<ds_dbw_msgs::msg::Battery>::SharedPtr pub_battery_;
  rclcpp::Publisher<ds_dbw_msgs::msg::BatteryTraction>::SharedPtr pub_battery_traction_;
  rclcpp::Publisher<ds_dbw_msgs::msg::EyeTracker>::SharedPtr pub_eye_tracker_;
  rclcpp::Publisher<ds_dbw_msgs::msg::TirePressures>::SharedPtr pub_tire_pressures_;
  rclcpp::Publisher<ds_dbw_msgs::msg::FuelLevel>::SharedPtr pub_fuel_level_;
  rclcpp::Publisher<ds_dbw_msgs::msg::TrafficSignInfo>::SharedPtr pub_traffic_sign_info_;
  rclcpp::Publisher<ds_dbw_msgs::msg::EcuInfo>::SharedPtr pub_ecu_info_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr pub_gps_;
  rclcpp::Publisher<sensor_msgs::msg::TimeReference>::SharedPtr pub_gps_time_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_vin_;      // Deprecated message
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_sys_enable_; // Deprecated message

  // Periodic timer
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr socketcan_timer_;

  // Time Synchronization
  dataspeed_can_msg_filters::ApproximateTime sync_imu_;
  dataspeed_can_msg_filters::ApproximateTime sync_misc_;
  bool debug_sync_ = false;
  void printSyncDelta(const can_msgs::msg::Frame::ConstSharedPtr &msg0, const can_msgs::msg::Frame::ConstSharedPtr &msg1, const char *name) const {
    if (debug_sync_) {
      const auto &stamp0 = msg0->header.stamp;
      const auto &stamp1 = msg1->header.stamp;
      RCLCPP_INFO(get_logger(), "Time: %u.%09u, %u.%09u, delta: %0.1fms for %s",
                  stamp0.sec, stamp0.nanosec, stamp1.sec, stamp1.nanosec,
                  std::abs((rclcpp::Time(stamp0) - rclcpp::Time(stamp1)).nanoseconds()) / 1e6, name);
    }
  }

  // SocketCAN interface
  template <typename T>
  void publishCAN(const T &msg);
  void recvSocketCAN(const can_frame& frame);
  bool socketcan_internal_ = false;
  std::string socketcan_dev_ = "can0";
  ds_dbw_can::CanSocket can_socket_;
};

} // namespace ds_dbw_can
