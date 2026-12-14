/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2023, Dataspeed Inc.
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

#if (__cplusplus < 201703L && !defined(_MSVC_LANG)) || (defined(_MSVC_LANG) && _MSVC_LANG < 201703L)
#error "The C++ standard must be C++17 or newer"
#endif

#include <stdint.h>
#include <stddef.h> // size_t
#include <string.h> // memset()
#include <cmath> // std::round(), std::abs()
#include <algorithm> // std::clamp()
#include <type_traits> // std::is_signed<>()
#include <bit> // std::endian
#include <array> // std::array
#include <ds_dbw_can/SAE_J1850_crc.hpp>

// Handle compiler differences
#if defined(__STRICT_ANSI__) || defined(_MSVC_LANG)
#define typeof(x) std::decay<decltype(x)>::type
#endif
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif
#ifndef M_PI
#define M_PI 3.14159265358979323846
#define M_PI_DBW
#endif
#ifdef _MSVC_LANG
#error MSVC does not support unaligned bitfield packing, which breaks most message structures by padding and increasing size
#endif

// Verify signedness of standard types
static_assert(std::is_signed<int8_t>());
static_assert(std::is_signed<int16_t>());
static_assert(std::is_signed<int32_t>());
static_assert(std::is_unsigned<uint8_t>());
static_assert(std::is_unsigned<uint16_t>());
static_assert(std::is_unsigned<uint32_t>());

// Verify little endian
#if __cplusplus > 201703L
static_assert(std::endian::native == std::endian::little);
#endif

namespace ds_dbw_can {

// CRC
static constexpr uint8_t MSG_NULL[7+1] = "\0\0\0\0\0\0\0"; // For static assertions
static constexpr uint8_t crc8(uint16_t id, const uint8_t *data, size_t len) {
    return j1850::crc8_can_msg(id, false, data, len);
}
static uint8_t crc8(uint16_t id, const void *ptr, size_t len) {
    return j1850::crc8_can_msg(id, false, (const uint8_t *)ptr, len);
}


#pragma pack(push, 1) // Pack structures to a single byte

enum class SystemSyncMode : uint8_t {
    None = 0, /* Overrides */
    Disengages = 1,
    AllOrNone = 2,
    AllOrNoneWithBtn = 3,
    Partial = 4,
    PartialWithBtn = 5,
    Dynamic = 6,
    DynamicWithBtn = 7,
};
static constexpr const char * systemSyncModeToString(SystemSyncMode x) {
    switch (x) {
        case SystemSyncMode::None:             return "None";
        case SystemSyncMode::Disengages:       return "Disengages";
        case SystemSyncMode::AllOrNone:        return "AllOrNone";
        case SystemSyncMode::AllOrNoneWithBtn: return "AllOrNoneWithBtn";
        case SystemSyncMode::Partial:          return "Partial";
        case SystemSyncMode::PartialWithBtn:   return "PartialWithBtn";
        case SystemSyncMode::Dynamic:          return "Dynamic";
        case SystemSyncMode::DynamicWithBtn:   return "DynamicWithBtn";
    }
    return "Unknown";
}

enum class CmdSrc : uint8_t {
    User = 0,
    ULC = 1,
    Remote = 2,
    Button = 3,
    CommsLoss = 4,
    Lockout = 5,
    Calibration = 6,
};
enum class Gear : uint8_t {
    None = 0,
    Park = 1,
    Reverse = 2,
    Neutral = 3,
    Drive = 4,
    Low = 5,
    Manual = 6,
    Sport = 7,
    Calibrate = 15,
};
static constexpr char gearToChar(Gear x) {
    switch (x) {
        case Gear::None:      return '-';
        case Gear::Park:      return 'P';
        case Gear::Reverse:   return 'R';
        case Gear::Neutral:   return 'N';
        case Gear::Drive:     return 'D';
        case Gear::Low:       return 'L';
        case Gear::Manual:    return 'M';
        case Gear::Sport:     return 'S';
        case Gear::Calibrate: return 'C';
    }
    return '?';
}
enum class GearManual : uint8_t {
    None = 0,
    M01 = 1,
    M02 = 2,
    M03 = 3,
    M04 = 4,
    M05 = 5,
    M06 = 6,
    M07 = 7,
    M08 = 8,
    M09 = 9,
    M10 = 10,
};
enum class TurnSignal : uint8_t {
    None = 0,
    Left = 1,
    Right = 2,
    Hazard = 3,
};
enum class PrkBrkStat : uint8_t {
    Unknown = 0,
    On = 1,
    Off = 2,
    Transition = 3,
};
enum class DriveMode : uint8_t {
    Unknown = 0,
    Normal = 1, // Standard
    Economy = 2,
    Comfort = 3,
    Sport = 4,
    TowHaul = 5,
    Snow = 6,
    Sand = 7,
    Mud = 8,
    Rock = 9,
    Baja = 10,
    Track = 11, // Race
};
enum class AwdMode : uint8_t { // All Wheel Drive (AWD) mode
    Unknown = 0,
    TwoHigh = 1,  // 2H
    FourAuto = 2, // 4A
    FourHigh = 3, // 4H
    FourLow = 4,  // 4L
};
enum class DiffLock : uint8_t {
    Unknown = 0,
    Unlocked = 1,
    Locked = 2,
};
enum class OnePedalMode : uint8_t {
    Unknown = 0,
    Off = 1,
    On = 2,
    Fault = 3,
};
// enum class FirmSuspension : uint8_t {
//     None = 0,
//     Off = 1,
//     On = 2,
// };
enum class Quality : uint8_t {
    Ok = 0,
    Partial = 1,
    NoData = 2,
    Fault = 3,
};

struct MsgSteerCmd {
    static constexpr size_t TIMEOUT_MS = 100;
    enum class CmdType : uint8_t {
        None = 0,
        Torque = 1,     // 0.0078125 Nm
        Angle = 2,      // 0.1 deg
        Curvature = 3,  // 0.0000061 1/m
        YawRate = 4,    // 0.015 deg/s
        SetOffset = 13, // 0.1 deg
        Percent = 14,   // 0.01 %
        Calibrate = 15, // 0.1 deg
    };
    enum class TrqPass : uint8_t {
        ReservedB = 0xB,
        ReservedC = 0xC,
        ReservedD = 0xD,
        ReservedE = 0xE,
        ReservedF = 0xF,
    };
    enum class Control : uint8_t {
        Unspecified = 0,
        ParkAssist = 1,
        LaneKeep = 2,
    };
    int16_t cmd; // Interpretation changes with cmd_type
    CmdType cmd_type :4;
    uint8_t enable :1;
    uint8_t clear :1;
    uint8_t ignore :1;
    uint8_t :1;
    uint8_t rate; // 4 deg/s, 0 for default, 255 for no limit
    uint8_t accel; // 100 deg/s^2, 0 for default, 255 for no limit
    Control control_mode :2;
    uint8_t :6;
    TrqPass torque_passthrough :4; // 10 %
    uint8_t rc :4;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCmdTorqueNm(float nm) {
        cmd = std::clamp<float>(std::round(nm / 0.0078125f), -INT16_MAX, INT16_MAX);
    }
    void setCmdAngleDeg(float deg, float deg_s = 0, float deg_s2 = 0) {
        cmd = std::clamp<float>(std::round(deg / 0.1f), -INT16_MAX, INT16_MAX);
        if (deg_s < 0 || std::isinf(deg_s)) {
            rate = UINT8_MAX; // Unlimited
        } else if (deg_s > 0) {
            rate = std::clamp<float>(std::round(deg_s / 4), 1, UINT8_MAX - 1);
        } else {
            rate = 0; // Default
        }
        if (deg_s2 < 0 || std::isinf(deg_s2)) {
            accel = UINT8_MAX; // Unlimited
        } else if (deg_s2 > 0) {
            accel = std::clamp<float>(std::round(deg_s2 / 100), 1, UINT8_MAX - 1);
        } else {
            accel = 0; // Default
        }
    }
    void setCmdAngleRad(float rad, float rad_s = 0, float rad_s2 = 0) {
        setCmdAngleDeg(rad * (float)(180 / M_PI), rad_s * (float)(180 / M_PI), rad_s2 * (float)(180 / M_PI));
    }
    void setCmdCurvMDeg(float curv, float deg_s = 0, float deg_s2 = 0) {
        cmd = std::clamp<float>(std::round(curv / 0.0000061f), -INT16_MAX, INT16_MAX);
        if (deg_s < 0 || std::isinf(deg_s)) {
            rate = UINT8_MAX; // Unlimited
        } else if (deg_s > 0) {
            rate = std::clamp<float>(std::round(deg_s / 4), 1, UINT8_MAX - 1);
        } else {
            rate = 0; // Default
        }
        if (deg_s2 < 0 || std::isinf(deg_s2)) {
            accel = UINT8_MAX; // Unlimited
        } else if (deg_s2 > 0) {
            accel = std::clamp<float>(std::round(deg_s2 / 100), 1, UINT8_MAX - 1);
        } else {
            accel = 0; // Default
        }
    }
    void setCmdCurvMRad(float curv, float rad_s = 0, float rad_s2 = 0) {
        setCmdCurvMDeg(curv, rad_s * (float)(180 / M_PI), rad_s2 * (float)(180 / M_PI));
    }
    void setCmdYawRateDegS(float yaw_deg_s, float deg_s = 0, float deg_s2 = 0) {
        cmd = std::clamp<float>(std::round(yaw_deg_s / 0.015f), -INT16_MAX, INT16_MAX);
        if (deg_s < 0 || std::isinf(deg_s)) {
            rate = UINT8_MAX; // Unlimited
        } else if (deg_s > 0) {
            rate = std::clamp<float>(std::round(deg_s / 4), 1, UINT8_MAX - 1);
        } else {
            rate = 0; // Default
        }
        if (deg_s2 < 0 || std::isinf(deg_s2)) {
            accel = UINT8_MAX; // Unlimited
        } else if (deg_s2 > 0) {
            accel = std::clamp<float>(std::round(deg_s2 / 100), 1, UINT8_MAX - 1);
        } else {
            accel = 0; // Default
        }
    }
    void setCmdYawRateRadS(float yaw_rad_s, float rad_s = 0, float rad_s2 = 0) {
        setCmdYawRateDegS(yaw_rad_s * (float)(180 / M_PI), rad_s * (float)(180 / M_PI), rad_s2 * (float)(180 / M_PI));
    }
    void setCmdPercentDeg(float percent, float deg_s = 0, float deg_s2 = 0) {
        cmd = std::clamp<float>(std::round(percent / 0.01f), -INT16_MAX, INT16_MAX);
        if (deg_s < 0 || std::isinf(deg_s)) {
            rate = UINT8_MAX; // Unlimited
        } else if (deg_s > 0) {
            rate = std::clamp<float>(std::round(deg_s / 4), 1, UINT8_MAX - 1);
        } else {
            rate = 0; // Default
        }
        if (deg_s2 < 0 || std::isinf(deg_s2)) {
            accel = UINT8_MAX; // Unlimited
        } else if (deg_s2 > 0) {
            accel = std::clamp<float>(std::round(deg_s2 / 100), 1, UINT8_MAX - 1);
        } else {
            accel = 0; // Default
        }
    }
    void setCmdPercentRad(float percent, float rad_s = 0, float rad_s2 = 0) {
        setCmdPercentDeg(percent, rad_s * (float)(180 / M_PI), rad_s2 * (float)(180 / M_PI));
    }
    void setTorquePassthroughPc(float percent) {
        if (!std::isnan(percent)) {
            torque_passthrough = (TrqPass)std::clamp<float>(std::round(percent * 0.1f), 0, 10);
        } else {
            torque_passthrough = (TrqPass)0;
        }
    }
    float cmdTorqueNm() const {
        return cmd * 0.0078125f;
    }
    float cmdAngleDeg() const {
        return cmd * 0.1f;
    }
    float cmdCurvM() const {
        return cmd * 0.0000061f;
    }
    float cmdYawRateDegS() const {
        return cmd * 0.015f;
    }
    float cmdPercent() const {
        return cmd * 0.01f;
    }
    float cmdAngleRateDegS() const {
        if (rate == 0) {
            return 0; // Default
        } else if (rate < UINT8_MAX) {
            return std::max<float>(rate * 4, 100); // Minimum of 100 deg/s
        } else {
            return INFINITY; // Unlimited
        }
    }
    float cmdAngleAccelDegS2() const {
        if (accel == 0) {
            return 0; // Default
        } else if (accel < UINT8_MAX) {
            return std::max<float>(accel * 100, 300); // Minimum of 300 deg/s^2
        } else {
            return INFINITY; // Unlimited
        }
    }
    float torquePassthroughPc() const {
        if (torque_passthrough < TrqPass::ReservedB) {
            return (unsigned)torque_passthrough * 10u; // 0-100%
        }
        return NAN; // Reserved
    }
    float torquePassthrough() const {
        if (torque_passthrough < TrqPass::ReservedB) {
            return (unsigned)torque_passthrough * 0.1f; // 0-1
        }
        return NAN; // Reserved
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgSteerCmd));
struct MsgSteerCmdRmt : public MsgSteerCmd {
    static constexpr uint32_t ID = 0x200;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(sizeof(MsgSteerCmdRmt) == sizeof(MsgSteerCmd));
struct MsgSteerCmdUsr : public MsgSteerCmd {
    static constexpr uint32_t ID = 0x210;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(sizeof(MsgSteerCmdUsr) == sizeof(MsgSteerCmd));
struct MsgSteerReport1 {
    static constexpr uint32_t ID = 0x0FF;
    static constexpr size_t PERIOD_MIN =  8;
    static constexpr size_t PERIOD_MS  = 10;
    static constexpr size_t PERIOD_MAX = 25;
    static constexpr size_t TIMEOUT_MS = 100;
    enum class CmdType : uint8_t {
        None = 0,
        Torque = 1,
        Angle = 2,
    };
    int16_t angle :15; // 0.1 deg
    uint8_t limiting_value :1;
    int16_t cmd :15; // 0.1 deg or 0.0078125 Nm
    uint8_t limiting_rate :1;
    int16_t torque: 9; // 0.0625 Nm
    CmdType cmd_type :2;
    uint8_t :1;
    uint8_t external_control :1;
    uint8_t override_active :1;
    uint8_t override_other :1;
    uint8_t override_latched :1;
    uint8_t ready :1;
    uint8_t enabled :1;
    uint8_t fault :1;
    uint8_t timeout :1;
    uint8_t bad_crc :1;
    uint8_t bad_rc :1;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setAngleDeg(float deg) {
        if (std::isfinite(deg)) {
            angle = std::clamp<float>(std::round(deg * 10), -(INT16_MAX >> 1), INT16_MAX >> 1);
        } else {
            angle = INT16_MIN >> 1;
        }
    }
    bool angleValid() const {
        return angle != INT16_MIN >> 1;
    }
    float angleDeg() const {
        if (angleValid()) {
            return angle * 0.1f;
        }
        return NAN;
    }
    float angleRad() const {
        return angleDeg() * (float)(M_PI / 180);
    }
    bool cmdValid() const {
        return cmd != INT16_MIN >> 1;
    }
    float cmdAngleDeg() const {
        if (cmdValid()) {
            return cmd * 0.1f;
        }
        return NAN;
    }
    float cmdAngleRad() const {
        return cmdAngleDeg() * (float)(M_PI / 180);
    }
    float cmdTorqueNm() const {
        if (cmdValid()) {
            return cmd * 0.0078125f;
        }
        return NAN;
    }
    void setCmd(MsgSteerCmd::CmdType type, float deg, float nm) {
        if (type == MsgSteerCmd::CmdType::Angle && std::isfinite(deg)) {
            cmd_type = CmdType::Angle;
            cmd = std::clamp<float>(deg * 10, -(INT16_MAX >> 1), INT16_MAX >> 1);
        } else if (type == MsgSteerCmd::CmdType::Torque && std::isfinite(nm)) {
            cmd_type = CmdType::Torque;
            cmd = std::clamp<float>(nm * 128, -(INT16_MAX >> 1), INT16_MAX >> 1);
        } else {
            cmd_type = CmdType::None;
            cmd = INT16_MIN >> 1;
        }
    }
    void setTorqueNm(float nm) {
        if (std::isfinite(nm)) {
            torque = std::clamp<float>(std::round(nm * 16), -(INT16_MAX >> 7), INT16_MAX >> 7);
        } else {
            torque = INT16_MIN >> 7;
        }
    }
    bool torqueValid() const {
        return torque != INT16_MIN >> 7;
    }
    float torqueNm() const {
        if (torqueValid()) {
            return torque * (float)0.0625;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgSteerReport1));
struct MsgSteerReport1Legacy {
    static constexpr uint32_t ID = 0x100;
    static constexpr size_t PERIOD_MIN =  8;
    static constexpr size_t PERIOD_MS  = 10;
    static constexpr size_t PERIOD_MAX = 25;
    static constexpr size_t TIMEOUT_MS = 100;
    enum class CmdType : uint8_t {
        None = 0,
        Torque = 1,
        Angle = 2,
    };
    int16_t angle :14; // 0.1 deg
    uint8_t limiting_value :1;
    uint8_t limiting_rate :1;
    int16_t cmd :14; // 0.1 deg or 0.0078125 Nm
    CmdType cmd_type :2;
    int8_t torque; // 0.0625 Nm
    uint8_t :4;
    uint8_t external_control :1;
    uint8_t override_active :1;
    uint8_t override_other :1;
    uint8_t override_latched :1;
    uint8_t ready :1;
    uint8_t enabled :1;
    uint8_t fault :1;
    uint8_t timeout :1;
    uint8_t bad_crc :1;
    uint8_t bad_rc :1;
    uint8_t rc :2;
    uint8_t crc;
    static MsgSteerReport1Legacy fromMsg(const MsgSteerReport1 &msg) {
        MsgSteerReport1Legacy legacy;
        memset(&legacy, 0x00, sizeof(legacy));
        if (msg.angleValid()) {
            legacy.angle = std::clamp<int16_t>(msg.angle, -(INT16_MAX >> 2), INT16_MAX >> 2);
        } else {
            legacy.angle = INT16_MIN >> 2;
        }
        legacy.limiting_value = msg.limiting_value;
        legacy.limiting_rate = msg.limiting_rate;
        if (msg.cmdValid()) {
            legacy.cmd = std::clamp<int16_t>(msg.cmd, -(INT16_MAX >> 2), INT16_MAX >> 2);
        } else {
            legacy.cmd = INT16_MIN >> 2;
        }
        legacy.cmd_type = (CmdType)msg.cmd_type;
        if (msg.torqueValid()) {
            legacy.torque = std::clamp<int16_t>(msg.torque, -INT8_MAX, INT8_MAX);
        } else {
            legacy.torque = INT8_MIN;
        }
        legacy.external_control = msg.external_control;
        legacy.override_active = msg.override_active;
        legacy.override_other = msg.override_other;
        legacy.override_latched = msg.override_latched;
        legacy.ready = msg.ready;
        legacy.enabled = msg.enabled;
        legacy.fault = msg.fault;
        legacy.timeout = msg.timeout;
        legacy.bad_crc = msg.bad_crc;
        legacy.bad_rc = msg.bad_rc;
        legacy.rc = msg.rc;
        legacy.setCrc();
        if (!msg.validCrc()) {
            legacy.crc ^= 0xA5;
        }
        return legacy;
    }
    static MsgSteerReport1 toMsg(const MsgSteerReport1Legacy &legacy) {
        MsgSteerReport1 msg;
        memset(&msg, 0x00, sizeof(msg));
        if (legacy.angleValid()) {
            msg.angle = legacy.angle;
        } else {
            msg.setAngleDeg(NAN);
        }
        msg.limiting_value = legacy.limiting_value;
        if (legacy.cmdValid()) {
            msg.cmd = legacy.cmd;
        } else {
            msg.setCmd(MsgSteerCmd::CmdType::None, NAN, NAN);
        }
        msg.limiting_rate = legacy.limiting_rate;
        if (legacy.torqueValid()) {
            msg.torque = legacy.torque;
        } else {
            msg.setTorqueNm(NAN);
        }
        msg.cmd_type = (MsgSteerReport1::CmdType)legacy.cmd_type;
        msg.external_control = legacy.external_control;
        msg.override_active = legacy.override_active;
        msg.override_other = legacy.override_other;
        msg.override_latched = legacy.override_latched;
        msg.ready = legacy.ready;
        msg.enabled = legacy.enabled;
        msg.fault = legacy.fault;
        msg.timeout = legacy.timeout;
        msg.bad_crc = legacy.bad_crc;
        msg.bad_rc = legacy.bad_rc;
        msg.rc = legacy.rc;
        msg.setCrc();
        if (!legacy.validCrc()) {
            msg.crc ^= 0xA5;
        }
        return msg;
    }
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setAngleDeg(float deg) {
        if (std::isfinite(deg)) {
            angle = std::clamp<float>(std::round(deg * 10), -(INT16_MAX >> 2), INT16_MAX >> 2);
        } else {
            angle = INT16_MIN >> 2;
        }
    }
    bool angleValid() const {
        return angle != INT16_MIN >> 2;
    }
    float angleDeg() const {
        if (angleValid()) {
            return angle * 0.1f;
        }
        return NAN;
    }
    float angleRad() const {
        return angleDeg() * (float)(M_PI / 180);
    }
    bool cmdValid() const {
        return cmd != INT16_MIN >> 2;
    }
    float cmdAngleDeg() const {
        if (cmdValid()) {
            return cmd * 0.1f;
        }
        return NAN;
    }
    float cmdAngleRad() const {
        return cmdAngleDeg() * (float)(M_PI / 180);
    }
    float cmdTorqueNm() const {
        if (cmdValid()) {
            return cmd * 0.0078125f;
        }
        return NAN;
    }
    void setCmd(MsgSteerCmd::CmdType type, float deg, float nm) {
        if (type == MsgSteerCmd::CmdType::Angle && std::isfinite(deg)) {
            cmd_type = CmdType::Angle;
            cmd = std::clamp<float>(deg * 10, -(INT16_MAX >> 2), INT16_MAX >> 2);
        } else if (type == MsgSteerCmd::CmdType::Torque && std::isfinite(nm)) {
            cmd_type = CmdType::Torque;
            cmd = std::clamp<float>(nm * 128, -(INT16_MAX >> 2), INT16_MAX >> 2);
        } else {
            cmd_type = CmdType::None;
            cmd = INT16_MIN >> 2;
        }
    }
    void setTorqueNm(float nm) {
        if (std::isfinite(nm)) {
            torque = std::clamp<float>(std::round(nm * 16), -INT8_MAX, INT8_MAX);
        } else {
            torque = INT8_MIN;
        }
    }
    bool torqueValid() const {
        return torque != INT8_MIN;
    }
    float torqueNm() const {
        if (torqueValid()) {
            return torque * (float)0.0625;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgSteerReport1Legacy));
struct MsgSteerReport2 {
    static constexpr uint32_t ID = 0x300;
    static constexpr size_t PERIOD_MS = 200;
    static constexpr size_t TIMEOUT_MS = 1000;
    uint8_t degraded :1;
    uint8_t degraded_cmd_type :1;
    uint8_t degraded_comms :1;
    uint8_t degraded_internal :1;
    uint8_t degraded_vehicle :1;
    uint8_t degraded_actuator :1;
    uint8_t :1;
    uint8_t :1;
    uint8_t fault_power :1;
    uint8_t fault_comms :1;
    uint8_t fault_internal :1;
    uint8_t fault_vehicle :1;
    uint8_t fault_actuator :1;
    uint8_t :1;
    uint8_t usb_connected :1;
    uint8_t hardware_disable :1;
    uint8_t actuator_temp; // 1 degC, -40 to 214 degC
    uint8_t :8;
    uint8_t limit_rate; // 4 deg/s, 255=unlimited
    uint16_t limit_value :10; // 1 deg, 1023=unlimited
    uint8_t :1;
    CmdSrc cmd_src :3;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        actuator_temp = UINT8_MAX;
        rc = save;
    }
    void setActuatorTempDegC(float deg_c) {
        if (std::isfinite(deg_c)) {
            actuator_temp = std::clamp<float>(deg_c + 40, 0, UINT8_MAX - 1);
        } else {
            actuator_temp = UINT8_MAX;
        }
    }
    void setActuatorTempDegC(int deg_c) {
        actuator_temp = std::clamp<int>(deg_c + 40, 0, UINT8_MAX - 1);
    }
    bool actuatorTempValid() const {
        return actuator_temp != UINT8_MAX;
    }
    float actuatorTempDegC() const {
        if (actuatorTempValid()) {
            return actuator_temp - 40;
        }
        return NAN;
    }
    void setLimitRateDegS(float deg_s) {
        if (std::isfinite(deg_s)) {
            limit_rate = std::clamp<float>(std::round(std::abs(deg_s / 4)), 0, UINT8_MAX - 1);
        } else {
            limit_rate = UINT8_MAX; // Unlimited
        }
    }
    float getLimitRateDegS() const {
        if (limit_rate != UINT8_MAX) {
            return limit_rate * 4;
        }
        return INFINITY; // Unlimited
    }
    void setLimitValueDeg(float deg) {
        if (std::isfinite(deg)) {
            limit_value = std::clamp<float>(std::round(std::abs(deg)), 0, (UINT16_MAX >> 6) - 1);
        } else {
            limit_value = UINT16_MAX >> 6; // Unlimited
        }
    }
    float getLimitValueDeg() const {
        if (limit_value != UINT16_MAX >> 6) {
            return limit_value;
        }
        return INFINITY; // Unlimited
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgSteerReport2));
struct MsgSteerReport3 {
    static constexpr uint32_t ID = 0x310;
    static constexpr size_t PERIOD_MS = 1000;
    static constexpr size_t TIMEOUT_MS = 3500;
    uint8_t degraded_comms_dbw :1;
    uint8_t degraded_comms_dbw_gateway :1;
    uint8_t degraded_comms_dbw_brake :1;
    uint8_t degraded_comms_dbw_thrtl :1;
    uint8_t degraded_comms_dbw_gear :1;
    uint8_t :1;
    uint8_t degraded_control_performance :1;
    uint8_t degraded_param_mismatch :1;
    uint8_t degraded_comms_vehicle :1;
    uint8_t :3;
    uint8_t degraded_comms_actuator :1;
    uint8_t :3;
    uint8_t degraded_vehicle_speed :1;
    uint8_t degraded_angle_sensor :1;
    uint8_t degraded_actuator_lane_keep_deny :1;
    uint8_t :2;
    uint8_t degraded_stall :1;
    uint8_t degraded_actuator_warm :1;
    uint8_t degraded_calibration :1;
    uint8_t fault_comms_dbw :1;
    uint8_t fault_comms_dbw_gateway :1;
    uint8_t fault_comms_dbw_brake :1;
    uint8_t fault_comms_dbw_thrtl :1;
    uint8_t fault_comms_dbw_gear :1;
    uint8_t :3;
    uint8_t fault_comms_vehicle :1;
    uint8_t :3;
    uint8_t fault_comms_actuator :1;
    uint8_t :3;
    uint8_t fault_vehicle_speed :1;
    uint8_t :2;
    uint8_t fault_actuator_lane_keep_deny :1;
    uint8_t fault_angle_sensor :1;
    uint8_t fault_torque_sensor_1 :1;
    uint8_t fault_torque_sensor_2 :1;
    uint8_t fault_torque_sensor_mismatch :1;
    uint8_t fault_actuator_torque_sensor :1;
    uint8_t fault_actuator_config :1;
    uint8_t fault_actuator_assist :1;
    uint8_t fault_actuator_hot :1;
    uint8_t fault_control_performance :1;
    uint8_t fault_param_mismatch :1;
    uint8_t fault_param_limits :1;
    uint8_t fault_calibration :1;
    uint8_t crc;
    void reset() {
        memset(this, 0x00, sizeof(*this));
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(8 == sizeof(MsgSteerReport3));
struct MsgSteerParamHash {
    static constexpr uint32_t ID = 0x330;
    static constexpr size_t PERIOD_MS = 5000;
    static constexpr size_t TIMEOUT_MS = 17500;
    uint32_t hash;
};
static_assert(4 == sizeof(MsgSteerParamHash));

struct MsgBrakeCmd {
    static constexpr size_t TIMEOUT_MS = 100;
    enum class CmdType : uint8_t {
        None = 0,       // Command      Rate limit
        Pressure = 1,   // 0.01 bar     10 bar/s
        Torque = 2,     // 1 Nm         1000 Nm/s
        Accel = 8,      // 0.001 m/s^2  1 m/s^3     (int16_t, signed)
        AccelAcc = 9,   // 0.001 m/s^2  1 m/s^3     (int16_t, signed)
        AccelAeb = 10,  // 0.001 m/s^2  1 m/s^3     (int16_t, signed)
        PedalRaw = 13,  // 0.01 %       10 %/s
        Percent = 14,   // 0.01 %       10 %/s
        Calibrate = 15,
    };
    enum class Precharge : uint8_t {
        None = 0,
        Level1 = 1,
        Level2 = 2,
    };
    uint16_t cmd; // Interpretation changes with cmd_type
    CmdType cmd_type :4;
    uint8_t enable :1;
    uint8_t clear :1;
    uint8_t ignore :1;
    uint8_t :1;
    uint8_t rate_inc; // See cmd_type, 0 for default, 255 for no limit
    uint8_t rate_dec; // See cmd_type, 0 for default, 255 for no limit
    uint8_t :8;
    uint8_t :2;
    Precharge precharge_aeb :2; // Only for platforms using ACC/AEB for brake control
    uint8_t rc :4;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCmdPressureBar(float bar, float bar_s_inc = 0, float bar_s_dec = 0) {
        cmd = std::clamp<float>(std::round(bar / 0.01f), 0, UINT16_MAX);
        if (bar_s_inc < 0 || std::isinf(bar_s_inc)) {
            rate_inc = UINT8_MAX; // Unlimited
        } else if (bar_s_inc > 0) {
            rate_inc = std::clamp<float>(std::round(bar_s_inc / 10), 1, UINT8_MAX - 1);
        } else {
            rate_inc = 0; // Default
        }
        if (bar_s_dec < 0 || std::isinf(bar_s_dec)) {
            rate_dec = UINT8_MAX; // Unlimited
        } else if (bar_s_dec > 0) {
            rate_dec = std::clamp<float>(std::round(bar_s_dec / 10), 1, UINT8_MAX - 1);
        } else {
            rate_dec = 0; // Default
        }
    }
    void setCmdTorqueNm(float nm, float nm_s_inc = 0, float nm_s_dec = 0) {
        cmd = std::clamp<float>(std::round(nm), 0, UINT16_MAX);
        if (nm_s_inc < 0 || std::isinf(nm_s_inc)) {
            rate_inc = UINT8_MAX; // Unlimited
        } else if (nm_s_inc > 0) {
            rate_inc = std::clamp<float>(std::round(nm_s_inc / 1000), 1, UINT8_MAX - 1);
        } else {
            rate_inc = 0; // Default
        }
        if (nm_s_dec < 0 || std::isinf(nm_s_dec)) {
            rate_dec = UINT8_MAX; // Unlimited
        } else if (nm_s_dec > 0) {
            rate_dec = std::clamp<float>(std::round(nm_s_dec / 1000), 1, UINT8_MAX - 1);
        } else {
            rate_dec = 0; // Default
        }
    }
    void setCmdAccelMpS(float accel, float jerk_inc = 0, float jerk_dec = 0) {
        cmd = (int16_t)std::clamp<float>(std::round(accel / 0.001f), -INT16_MAX, INT16_MAX);
        if (jerk_inc < 0 || std::isinf(jerk_inc)) {
            rate_inc = UINT8_MAX; // Unlimited
        } else if (jerk_inc > 0) {
            rate_inc = std::clamp<float>(std::round(jerk_inc), 1, UINT8_MAX - 1);
        } else {
            rate_inc = 0; // Default
        }
        if (jerk_dec < 0 || std::isinf(jerk_dec)) {
            rate_dec = UINT8_MAX; // Unlimited
        } else if (jerk_dec > 0) {
            rate_dec = std::clamp<float>(std::round(jerk_dec), 1, UINT8_MAX - 1);
        } else {
            rate_dec = 0; // Default
        }
    }
    void setCmdPercent(float x, float inc = 0, float dec = 0) {
        cmd = std::clamp<float>(std::round(x / 0.01f), 0, UINT16_MAX);
        if (inc < 0 || std::isinf(inc)) {
            rate_inc = UINT8_MAX; // Unlimited
        } else if (inc > 0) {
            rate_inc = std::clamp<float>(std::round(inc / 10), 1, UINT8_MAX - 1);
        } else {
            rate_inc = 0; // Default
        }
        if (dec < 0 || std::isinf(dec)) {
            rate_dec = UINT8_MAX; // Unlimited
        } else if (dec > 0) {
            rate_dec = std::clamp<float>(std::round(dec / 10), 1, UINT8_MAX - 1);
        } else {
            rate_dec = 0; // Default
        }
    }
    float cmdPressureBar() const {
        return cmd * 0.01f;
    }
    uint16_t cmdTorqueNmU16() const {
        return cmd;
    }
    float cmdTorqueNm() const {
        return cmd;
    }
    int16_t cmdAccelMpSx1000() const {
        return (int16_t)cmd;
    }
    float cmdAccelMpS() const {
        return (int16_t)cmd * 0.001f;
    }
    uint16_t cmdPercentU16() const {
        constexpr uint16_t MAX = 100 / 0.01;
        if (cmd < MAX) {
            return (cmd * UINT16_MAX) / MAX;
        }
        return UINT16_MAX;
    }
    float cmdPercent() const {
        return cmd * 0.01f;
    }
    float cmdRateIncBarS() const {
        if (rate_inc == 0) {
            return 0; // Default
        } else if (rate_inc < UINT8_MAX) {
            return std::max<float>(rate_inc * 10, 20); // Minimum of 20 bar/s
        } else {
            return INFINITY; // Unlimited
        }
    }
    float cmdRateDecBarS() const {
        if (rate_dec == 0) {
            return 0; // Default
        } else if (rate_dec < UINT8_MAX) {
            return std::max<float>(rate_dec * 10, 20); // Minimum of 20 bar/s
        } else {
            return INFINITY; // Unlimited
        }
    }
    float cmdRateIncNmS() const {
        if (rate_inc == 0) {
            return 0; // Default
        } else if (rate_inc < UINT8_MAX) {
            return std::max<float>(rate_inc * 1e3f, 2e3f); // Minimum of 2 kNm/s
        } else {
            return INFINITY; // Unlimited
        }
    }
    float cmdRateDecNmS() const {
        if (rate_dec == 0) {
            return 0; // Default
        } else if (rate_dec < UINT8_MAX) {
            return std::max<float>(rate_dec * 1e3f, 2e3f); // Minimum of 2 kNm/s
        } else {
            return INFINITY; // Unlimited
        }
    }
    float cmdRateIncMS3() const {
        if (rate_inc == 0) {
            return 0; // Default
        } else if (rate_inc < UINT8_MAX) {
            return std::max(rate_inc, (uint8_t)5); // Minimum of 5 m/s^3
        } else {
            return INFINITY; // Unlimited
        }
    }
    float cmdRateDecMS3() const {
        if (rate_dec == 0) {
            return 0; // Default
        } else if (rate_dec < UINT8_MAX) {
            return std::max(rate_dec, (uint8_t)5); // Minimum of 5 m/s^3
        } else {
            return INFINITY; // Unlimited
        }
    }
    float cmdRateIncPercentS() const {
        if (rate_inc == 0) {
            return 0; // Default
        } else if (rate_inc < UINT8_MAX) {
            return std::max<float>(rate_inc * 10, 50); // Minimum of 50 %/s
        } else {
            return INFINITY; // Unlimited
        }
    }
    float cmdRateDecPercentS() const {
        if (rate_dec == 0) {
            return 0; // Default
        } else if (rate_dec < UINT8_MAX) {
            return std::max<float>(rate_dec * 10, 50); // Minimum of 50 %/s
        } else {
            return INFINITY; // Unlimited
        }
    }
    uint16_t cmdRateIncNmSU16() const { // Nm/ms (0.001Nm/s)
        if (rate_inc == 0) {
            return 0; // Default
        } else if (rate_inc < UINT8_MAX) {
            return std::max<uint16_t>(rate_inc, 2); // Minimum of 2 kNm/s
        } else {
            return UINT16_MAX; // Unlimited
        }
    }
    uint16_t cmdRateDecNmSU16() const { // Nm/ms (0.001Nm/s)
        if (rate_dec == 0) {
            return 0; // Default
        } else if (rate_dec < UINT8_MAX) {
            return std::max<uint16_t>(rate_dec, 2); // Minimum of 2 kNm/s
        } else {
            return UINT16_MAX; // Unlimited
        }
    }
    int16_t cmdRateIncMS3I16() const {
        if (rate_inc == 0) {
            return 0; // Default
        } else if (rate_inc < UINT8_MAX) {
            return std::max(rate_inc, (uint8_t)5); // Minimum of 5 m/s^3
        } else {
            return INT16_MAX; // Unlimited
        }
    }
    int16_t cmdRateDecMS3I16() const {
        if (rate_dec == 0) {
            return 0; // Default
        } else if (rate_dec < UINT8_MAX) {
            return std::max(rate_dec, (uint8_t)5); // Minimum of 5 m/s^3
        } else {
            return INT16_MAX; // Unlimited
        }
    }
    uint16_t cmdRateIncPercentSU16() const { // %/ms (0.001%/s)
        if (rate_inc == 0) {
            return 0; // Default
        } else if (rate_inc < UINT8_MAX) {
            return std::max<uint32_t>((rate_inc << 16) / (10u * 1000u), (uint16_t)(50e-2 * 1e-3 * UINT16_MAX)); // Minimum of 50 %/s
        } else {
            return UINT16_MAX; // Unlimited
        }
    }
    uint16_t cmdRateDecPercentSU16() const { // %/ms (0.001%/s)
        if (rate_dec == 0) {
            return 0; // Default
        } else if (rate_dec < UINT8_MAX) {
            return std::max<uint32_t>((rate_dec << 16) / (10u * 1000u), (uint16_t)(50e-2 * 1e-3 * UINT16_MAX)); // Minimum of 50 %/s
        } else {
            return UINT16_MAX; // Unlimited
        }
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgBrakeCmd));
struct MsgBrakeCmdRmt : public MsgBrakeCmd {
    static constexpr uint32_t ID = 0x201;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(sizeof(MsgBrakeCmdRmt) == sizeof(MsgBrakeCmd));
struct MsgBrakeCmdUsr : public MsgBrakeCmd {
    static constexpr uint32_t ID = 0x211;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(sizeof(MsgBrakeCmdUsr) == sizeof(MsgBrakeCmd));
struct MsgBrakeCmdUlc : public MsgBrakeCmd {
    static constexpr uint32_t ID = 0x221;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(sizeof(MsgBrakeCmdUlc) == sizeof(MsgBrakeCmd));
struct MsgBrakeReport1 {
    static constexpr uint32_t ID = 0x101;
    static constexpr size_t PERIOD_MIN = 15;
    static constexpr size_t PERIOD_MS  = 20;
    static constexpr size_t PERIOD_MAX = 25;
    static constexpr size_t TIMEOUT_MS = 100;
    typedef MsgBrakeCmd::CmdType CmdType;
    /* Units for input     cmd          output
     * Pressure: 0.05 bar  0.05 bar     0.05 bar
     * Torque:   4 Nm      4 Nm         4 Nm
     * Accel:    4 Nm      0.005 m/s^2  0.005 m/s^2
     * PedalRaw  0.025 %   0.025 %      0.025 %
     * Percent   0.025 %   0.025 %      0.025 %
     */
    uint16_t input :12; // Interpretation changes with cmd_type, 4095=unknown
    uint8_t btsi :1;
    uint8_t yield_request :1; // Request throttle to yield to brakes
    uint8_t limiting_value :1;
    uint8_t limiting_rate :1;
    uint16_t cmd :12; // Interpretation changes with cmd_type, 4095=unknown
    CmdType cmd_type :4;
    uint16_t output :12; // Interpretation changes with cmd_type, 4095=unknown
    uint8_t external_control :1;
    uint8_t override_active :1;
    uint8_t override_other :1;
    uint8_t override_latched :1;
    uint8_t ready :1;
    uint8_t enabled :1;
    uint8_t fault :1;
    uint8_t timeout :1;
    uint8_t bad_crc :1;
    uint8_t bad_rc :1;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setPressureBar(float in_bar, float cmd_bar, float out_bar) {
        cmd_type = CmdType::Pressure;
        if (std::isfinite(in_bar)) {
            input = std::clamp<float>(in_bar / 0.05f, 0, (UINT16_MAX >> 4) - 1);
        } else {
            input = UINT16_MAX >> 4;
        }
        if (std::isfinite(cmd_bar)) {
            cmd = std::clamp<float>(cmd_bar / 0.05f, 0, (UINT16_MAX >> 4) - 1);
        } else {
            cmd = UINT16_MAX >> 4;
        }
        if (std::isfinite(out_bar)) {
            output = std::clamp<float>(out_bar / 0.05f, 0, (UINT16_MAX >> 4) - 1);
        } else {
            output = UINT16_MAX >> 4;
        }
    }
    void setTorqueNm(float in_nm, float cmd_nm, float out_nm) {
        cmd_type = CmdType::Torque;
        if (std::isfinite(in_nm)) {
            input = std::clamp<float>(in_nm / 4, 0, (UINT16_MAX >> 4) - 1);
        } else {
            input = UINT16_MAX >> 4;
        }
        if (std::isfinite(cmd_nm)) {
            cmd = std::clamp<float>(cmd_nm / 4, 0, (UINT16_MAX >> 4) - 1);
        } else {
            cmd = UINT16_MAX >> 4;
        }
        if (std::isfinite(out_nm)) {
            output = std::clamp<float>(out_nm / 4, 0, (UINT16_MAX >> 4) - 1);
        } else {
            output = UINT16_MAX >> 4;
        }
    }
    void setAccel(uint16_t in_nm, int16_t cmd_ms2_x1k, int16_t out_ms2_x1k) {
        cmd_type = CmdType::Accel;
        if (in_nm != UINT16_MAX) {
            input = std::clamp<uint16_t>(in_nm / 4, 0, (UINT16_MAX >> 4) - 1);
        } else {
            input = UINT16_MAX >> 4;
        }
        if (cmd_ms2_x1k != INT16_MIN) {
            cmd = std::clamp<int16_t>(cmd_ms2_x1k / 5, -(INT16_MAX >> 4), INT16_MAX >> 4);
        } else {
            cmd = (uint16_t)INT16_MIN >> 4;
        }
        if (out_ms2_x1k != INT16_MIN) {
            output = std::clamp<int16_t>(out_ms2_x1k / 5, -(INT16_MAX >> 4), INT16_MAX >> 4);
        } else {
            output = (uint16_t)INT16_MIN >> 4;
        }
    }
    void setAccelAcc(uint16_t in_nm, int16_t cmd_ms2, int16_t out_ms2) {
        setAccel(in_nm, cmd_ms2, out_ms2);
        cmd_type = CmdType::AccelAcc;
    }
    void setAccelAeb(uint16_t in_nm, int16_t cmd_ms2, int16_t out_ms2) {
        setAccel(in_nm, cmd_ms2, out_ms2);
        cmd_type = CmdType::AccelAeb;
    }
    void setPercent(float in_pc, float cmd_pc, float out_pc) {
        cmd_type = CmdType::Percent;
        if (std::isfinite(in_pc)) {
            input = std::clamp<float>(in_pc / 0.025f, 0, (UINT16_MAX >> 4) - 1);
        } else {
            input = UINT16_MAX >> 4;
        }
        if (std::isfinite(cmd_pc)) {
            cmd = std::clamp<float>(cmd_pc / 0.025f, 0, (UINT16_MAX >> 4) - 1);
        } else {
            cmd = UINT16_MAX >> 4;
        }
        if (std::isfinite(out_pc)) {
            output = std::clamp<float>(out_pc / 0.025f, 0, (UINT16_MAX >> 4) - 1);
        } else {
            output = UINT16_MAX >> 4;
        }
    }
    void setPedalRaw(float in_pc, float cmd_pc, float out_pc) {
        setPercent(in_pc, cmd_pc, out_pc);
        cmd_type = CmdType::PedalRaw;
    }
    void setPercentU16(uint16_t in_pc, uint16_t cmd_pc, uint16_t out_pc) {
        cmd_type = CmdType::Percent;
        constexpr uint16_t MAX = 100 / 0.025;
        input  = (in_pc  * MAX) / UINT16_MAX;
        cmd    = (cmd_pc * MAX) / UINT16_MAX;
        output = (out_pc * MAX) / UINT16_MAX;
    }
    void setPedalRawU16(uint16_t in_pc, uint16_t cmd_pc, uint16_t out_pc) {
        setPercentU16(in_pc, cmd_pc, out_pc);
        cmd_type = CmdType::PedalRaw;
    }
    void setTorqueNmU16(uint16_t in_nm, uint16_t cmd_nm, uint16_t out_nm) {
        cmd_type = CmdType::Torque;
        input  = std::clamp<uint16_t>(in_nm  / 4, 0, (UINT16_MAX >> 4) - 1);
        cmd    = std::clamp<uint16_t>(cmd_nm / 4, 0, (UINT16_MAX >> 4) - 1);
        output = std::clamp<uint16_t>(out_nm / 4, 0, (UINT16_MAX >> 4) - 1);
    }
    int32_t cmdRawSigned() const {
        switch (cmd_type) { // No default case, explicitly specify all cases
            case CmdType::Accel:
            case CmdType::AccelAcc:
            case CmdType::AccelAeb:
                if ((int16_t)(cmd << 4) != INT16_MIN) {
                    return (int16_t)(cmd << 4) >> 4; // Sign extend bit-field
                }
                return 0;
            case CmdType::Pressure:
            case CmdType::Torque:
            case CmdType::PedalRaw:
            case CmdType::Percent:
                if (cmd != (uint16_t)(UINT16_MAX >> 4)) {
                    return cmd;
                }
                return 0;
            case CmdType::None:
            case CmdType::Calibrate:
                return 0;
        }
        return 0;
    }
    bool cmdNonZero() const {
        switch (cmd_type) { // No default case, explicitly specify all cases
            case CmdType::Accel:
            case CmdType::AccelAcc:
            case CmdType::AccelAeb:
                return cmdRawSigned() < 0;
            case CmdType::Pressure:
            case CmdType::Torque:
            case CmdType::PedalRaw:
            case CmdType::Percent:
                return cmdRawSigned() > 0;
            case CmdType::None:
            case CmdType::Calibrate:
                return false;
        }
        return false;
    }
    bool inputDominant() const {
        switch (cmd_type) { // No default case, explicitly specify all cases
            case CmdType::Accel:
            case CmdType::AccelAcc:
            case CmdType::AccelAeb:
            case CmdType::Torque:
                if (input != UINT16_MAX >> 4) {
                    constexpr uint16_t THRESH = 1000 / 4; // 1000 Nm
                    return input > THRESH;
                }
                return false;
            case CmdType::Pressure:
                if (input != UINT16_MAX >> 4) {
                    constexpr uint16_t THRESH = 5 / 0.05; // 5 bar
                    return input > THRESH;
                }
                return false;
            case CmdType::PedalRaw:
                if (input != UINT16_MAX >> 4 && output != UINT16_MAX >> 4) {
                    constexpr uint16_t THRESH = 2 / 0.025; // 2%
                    return input > THRESH && input + THRESH > output;
                }
                return false;
            case CmdType::Percent:
                if (input != UINT16_MAX >> 4) {
                    constexpr uint16_t THRESH = 10 / 0.025; // 10%
                    return input > THRESH;
                }
                return false;
            case CmdType::None:
            case CmdType::Calibrate:
                return false;
        }
        return false;
    }
    void getPressureBar(float &in_bar, float &cmd_bar, float &out_bar) const {
        if (input != UINT16_MAX >> 4) {
            in_bar = input * 0.05f;
        } else {
            in_bar = NAN;
        }
        if (cmd != UINT16_MAX >> 4) {
            cmd_bar = cmd * 0.05f;
        } else {
            cmd_bar = NAN;
        }
        if (output != UINT16_MAX >> 4) {
            out_bar = output * 0.05f;
        } else {
            out_bar = NAN;
        }
    }
    void getTorqueNm(float &in_nm, float &cmd_nm, float &out_nm) const {
        if (input != UINT16_MAX >> 4) {
            in_nm = input * 4.0f;
        } else {
            in_nm = NAN;
        }
        if (cmd != UINT16_MAX >> 4) {
            cmd_nm = cmd * 4.0f;
        } else {
            cmd_nm = NAN;
        }
        if (output != UINT16_MAX >> 4) {
            out_nm = output * 4.0f;
        } else {
            out_nm = NAN;
        }
    }
    void getAccel(float &in_nm, float &cmd_ms2, float &out_ms2) const {
        if (input != UINT16_MAX >> 4) {
            in_nm = input * 4.0f;
        } else {
            in_nm = NAN;
        }
        if ((int16_t)(cmd << 4) != INT16_MIN) {
            cmd_ms2 = ((int16_t)(cmd << 4) >> 4) * 0.005f;
        } else {
            cmd_ms2 = NAN;
        }
        if ((int16_t)(output << 4) != INT16_MIN) {
            out_ms2 = ((int16_t)(output << 4) >> 4) * 0.005f;
        } else {
            out_ms2 = NAN;
        }
    }
    void getPercent(float &in_pc, float &cmd_pc, float &out_pc) const {
        if (input != UINT16_MAX >> 4) {
            in_pc = input * 0.025f;
        } else {
            in_pc = NAN;
        }
        if (cmd != UINT16_MAX >> 4) {
            cmd_pc = cmd * 0.025f;
        } else {
            cmd_pc = NAN;
        }
        if (output != UINT16_MAX >> 4) {
            out_pc = output * 0.025f;
        } else {
            out_pc = NAN;
        }
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgBrakeReport1));
struct MsgBrakeReport2 {
    static constexpr uint32_t ID = 0x301;
    static constexpr size_t PERIOD_MS = 200;
    static constexpr size_t TIMEOUT_MS = 1000;
    enum class BrkAvlMode : uint8_t {
        Unlimited = 0,
        SecondsX2 = 1,
        MillisecondsX100 = 2,
    };
    enum class BrkInfDur : uint8_t { // Brake infinite duration
        Unsupported = 0,
        UnlimitedWithPartialToggle = 1,
        PrimaryOnlySecondaryRecharge = 2,
        SecondaryOnlyPrimaryRecharge = 3,
    };
    uint8_t degraded :1;
    uint8_t degraded_cmd_type :1;
    uint8_t degraded_comms :1;
    uint8_t degraded_internal :1;
    uint8_t degraded_vehicle :1;
    uint8_t degraded_actuator :1;
    uint8_t :1;
    uint8_t :1;
    uint8_t fault_power :1;
    uint8_t fault_comms :1;
    uint8_t fault_internal :1;
    uint8_t fault_vehicle :1;
    uint8_t fault_actuator :1;
    uint8_t :1;
    uint8_t usb_connected :1;
    uint8_t hardware_disable :1;
    uint8_t actuator_temp; // 1 degC, -40 to 214 degC
    uint16_t limit_value :10; // 0.1 %, 0.2 bar, 0.02 m/s^2, 1023=unlimited
    BrkInfDur brake_available_partial_inf :2;
    uint8_t comms_loss_armed :1;
    uint8_t req_park_brake :1;
    uint8_t req_shift_park :1;
    uint8_t brake_available_full :1;
    uint8_t brake_available_duration; // 2 sec or 100ms
    BrkAvlMode brake_available_mux :2;
    uint8_t external_button :1;
    CmdSrc cmd_src :3;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        actuator_temp = UINT8_MAX;
        rc = save;
    }
    void setActuatorTempDegC(float deg_c) {
        if (std::isfinite(deg_c)) {
            actuator_temp = std::clamp<float>(deg_c + 40, 0, UINT8_MAX - 1);
        } else {
            actuator_temp = UINT8_MAX;
        }
    }
    void setActuatorTempDegC(int deg_c) {
        actuator_temp = std::clamp<int>(deg_c + 40, 0, UINT8_MAX - 1);
    }
    bool actuatorTempValid() const {
        return actuator_temp != UINT8_MAX;
    }
    float actuatorTempDegC() const {
        if (actuatorTempValid()) {
            return actuator_temp - 40;
        }
        return NAN;
    }
    void setLimitValuePercentU16(uint16_t percent, bool valid) {
        if (valid) {
            constexpr uint16_t MAX = 100 / 0.1;
            limit_value = (percent  * MAX) / UINT16_MAX;
        } else {
            limit_value = UINT16_MAX >> 6; // Unlimited
        }
    }
    void setLimitValuePercent(float percent) {
        if (std::isfinite(percent)) {
            limit_value = std::clamp<float>(std::round(std::abs(percent) / 0.1f), 0, (UINT16_MAX >> 6) - 1);
        } else {
            limit_value = UINT16_MAX >> 6; // Unlimited
        }
    }
    float getLimitValuePercent() const {
        if (limit_value != UINT16_MAX >> 6) {
            return limit_value * 0.1f;
        }
        return INFINITY; // Unlimited
    }
    void setLimitValuePressureBar(float bar) {
        if (std::isfinite(bar)) {
            limit_value = std::clamp<float>(std::round(std::abs(bar) / 0.2f), 0, (UINT16_MAX >> 6) - 1);
        } else {
            limit_value = UINT16_MAX >> 6; // Unlimited
        }
    }
    float getLimitValuePressureBar() const {
        if (limit_value != UINT16_MAX >> 6) {
            return limit_value * 0.2f;
        }
        return INFINITY; // Unlimited
    }
    void setLimitValueDecelMps2x1k(int16_t ms2_x1k) {
        if (ms2_x1k != INT16_MIN) {
            limit_value = std::clamp<uint16_t>(std::abs(ms2_x1k) / 20, 0, (UINT16_MAX >> 6) - 1);
        } else {
            limit_value = UINT16_MAX >> 6; // Unlimited
        }
    }
    float getLimitValueDecelMps2() const {
        if (limit_value != UINT16_MAX >> 6) {
            return limit_value * 0.02f;
        }
        return INFINITY; // Unlimited
    }
    void setBrkAvailDurUnlimited() {
        brake_available_mux = BrkAvlMode::Unlimited;
    }
    void setBrkAvailDurSec(uint16_t seconds, uint16_t seconds_full, uint16_t offset = 0) {
        brake_available_mux = BrkAvlMode::SecondsX2;
        if (seconds != UINT16_MAX) {
            if (seconds > offset) {
                brake_available_duration = std::min<uint16_t>((seconds - offset) / 2, UINT8_MAX - 1);
            } else {
                brake_available_duration = 0;
            }
            brake_available_full = seconds >= seconds_full;
        } else {
            brake_available_duration = UINT8_MAX;
            brake_available_full = false;
        }
    }
    void setBrkAvailDurMs(uint32_t ms, uint32_t ms_full) {
        brake_available_mux = BrkAvlMode::MillisecondsX100;
        if (ms != UINT32_MAX) {
            brake_available_duration = std::min<uint16_t>(ms / 100, UINT8_MAX - 1);
            brake_available_full = ms >= ms_full;
        } else {
            brake_available_duration = UINT8_MAX;
            brake_available_full = false;
        }
    }
    bool brkAvailDurValid() const {
        return brake_available_duration != UINT8_MAX;
    }
    float brkAvailDurSec() const {
        if (brake_available_mux == BrkAvlMode::Unlimited) {
            return INFINITY;
        } else if (brkAvailDurValid()) {
            if (brake_available_mux == BrkAvlMode::SecondsX2) {
                return brake_available_duration * 2;
            }
            if (brake_available_mux == BrkAvlMode::MillisecondsX100) {
                return brake_available_duration * 0.1f;
            }
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgBrakeReport2));
struct MsgBrakeReport3 {
    static constexpr uint32_t ID = 0x311;
    static constexpr size_t PERIOD_MS = 1000;
    static constexpr size_t TIMEOUT_MS = 3500;
    uint8_t degraded_comms_dbw :1;
    uint8_t degraded_comms_dbw_gateway :1;
    uint8_t degraded_comms_dbw_steer :1;
    uint8_t degraded_comms_dbw_thrtl :1;
    uint8_t degraded_comms_dbw_gear :1;
    uint8_t :1;
    uint8_t degraded_control_performance :1;
    uint8_t degraded_param_mismatch :1;
    uint8_t degraded_comms_vehicle :1;
    uint8_t degraded_actuator_pedal_sensor :1;
    uint8_t degraded_external_input_mismatch :1;
    uint8_t degraded_hold_duration :1;
    uint8_t degraded_comms_actuator :1;
    uint8_t degraded_comms_actuator_1 :1;
    uint8_t degraded_comms_actuator_2 :1;
    uint8_t degraded_bped_feedback :1;
    uint8_t degraded_vehicle_speed :1;
    uint8_t degraded_btsi_stuck_low :1;
    uint8_t degraded_btsi_stuck_high :1;
    uint8_t degraded_actuator_aeb_deny :1;
    uint8_t degraded_actuator_1 :1;
    uint8_t degraded_actuator_2 :1;
    uint8_t degraded_actuator_warm :1;
    uint8_t degraded_calibration :1;
    uint8_t fault_comms_dbw :1;
    uint8_t fault_comms_dbw_gateway :1;
    uint8_t fault_comms_dbw_steer :1;
    uint8_t fault_comms_dbw_thrtl :1;
    uint8_t fault_comms_dbw_gear :1;
    uint8_t :3;
    uint8_t fault_comms_vehicle :1;
    uint8_t :3;
    uint8_t fault_comms_actuator :1;
    uint8_t fault_comms_actuator_1 :1;
    uint8_t fault_comms_actuator_2 :1;
    uint8_t :1;
    uint8_t fault_vehicle_speed :1;
    uint8_t fault_actuator_acc_deny :1;
    uint8_t fault_actuator_pedal_sensor :1;
    uint8_t fault_bped_sensor_1 :1;
    uint8_t fault_bped_sensor_2 :1;
    uint8_t fault_bped_sensor_mismatch :1;
    uint8_t fault_actuator_1 :1;
    uint8_t fault_actuator_2 :1;
    uint8_t :1;
    uint8_t fault_actuator_config :1;
    uint8_t fault_actuator_hold_duration :1;
    uint8_t fault_actuator_hot :1;
    uint8_t fault_control_performance :1;
    uint8_t fault_param_mismatch :1;
    uint8_t fault_param_limits :1;
    uint8_t fault_calibration :1;
    uint8_t crc;
    void reset() {
        memset(this, 0x00, sizeof(*this));
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(8 == sizeof(MsgBrakeReport3));
struct MsgBrakeParamHash {
    static constexpr uint32_t ID = 0x331;
    static constexpr size_t PERIOD_MS = 5000;
    static constexpr size_t TIMEOUT_MS = 17500;
    uint32_t hash;
};
static_assert(4 == sizeof(MsgBrakeParamHash));

struct MsgThrtlCmd {
    static constexpr size_t TIMEOUT_MS = 100;
    enum class CmdType : uint8_t {
        None = 0,
        PedalRaw = 13,
        Percent = 14,
        Calibrate = 15,
    };
    uint16_t cmd; // 0.025 %
    CmdType cmd_type :4;
    uint8_t enable :1;
    uint8_t clear :1;
    uint8_t ignore :1;
    uint8_t :1; // Launch
    uint8_t rate_inc; // 10 %/s, 0 for default, 255 for no limit
    uint8_t rate_dec; // 10 %/s, 0 for default, 255 for no limit
    uint8_t :8;
    uint8_t :4;
    uint8_t rc :4;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCmdPercent(float percent, float inc_percent_s = 0, float dec_percent_s = 0) {
        cmd = std::clamp<float>(std::round(percent / 0.025f), 0, UINT16_MAX);
        if (inc_percent_s < 0 || std::isinf(inc_percent_s)) {
            rate_inc = UINT8_MAX; // Unlimited
        } else if (inc_percent_s > 0) {
            rate_inc = std::clamp<float>(std::round(inc_percent_s / 10), 1, UINT8_MAX - 1);
        } else {
            rate_inc = 0; // Default
        }
        if (dec_percent_s < 0 || std::isinf(dec_percent_s)) {
            rate_dec = UINT8_MAX; // Unlimited
        } else if (dec_percent_s > 0) {
            rate_dec = std::clamp<float>(std::round(dec_percent_s / 10), 1, UINT8_MAX - 1);
        } else {
            rate_dec = 0; // Default
        }
    }
    float cmdPercent() const {
        return cmd * 0.025f;
    }
    float cmdRateIncPercentS() const {
        if (rate_inc == 0) {
            return 0; // Default
        } else if (rate_inc < UINT8_MAX) {
            return std::max<float>(rate_inc * 10, 100); // Minimum of 100 %/s
        } else {
            return INFINITY; // Unlimited
        }
    }
    float cmdRateDecPercentS() const {
        if (rate_dec == 0) {
            return 0; // Default
        } else if (rate_dec < UINT8_MAX) {
            return std::max<float>(rate_dec * 10, 100); // Minimum of 100 %/s
        } else {
            return INFINITY; // Unlimited
        }
    }
    uint16_t cmdPercentU16() const {
        constexpr uint16_t MAX = 100 / 0.025;
        if (cmd < MAX) {
            return (cmd * UINT16_MAX) / MAX;
        }
        return UINT16_MAX;
    }
    uint16_t cmdRateIncPercentSU16() const { // %/ms (0.001%/s)
        if (rate_inc == 0) {
            return 0; // Default
        } else if (rate_inc < UINT8_MAX) {
            return std::max<uint32_t>((rate_inc << 16) / (10u * 1000u), (uint16_t)(100e-2 * 1e-3 * UINT16_MAX)); // Minimum of 100 %/s
        } else {
            return UINT16_MAX; // Unlimited
        }
    }
    uint16_t cmdRateDecPercentSU16() const { // %/ms (0.001%/s)
        if (rate_dec == 0) {
            return 0; // Default
        } else if (rate_dec < UINT8_MAX) {
            return std::max<uint32_t>((rate_dec << 16) / (10u * 1000u), (uint16_t)(100e-2 * 1e-3 * UINT16_MAX)); // Minimum of 100 %/s
        } else {
            return UINT16_MAX; // Unlimited
        }
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgThrtlCmd));
struct MsgThrtlCmdRmt : public MsgThrtlCmd {
    static constexpr uint32_t ID = 0x202;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(sizeof(MsgThrtlCmdRmt) == sizeof(MsgThrtlCmd));
struct MsgThrtlCmdUsr : public MsgThrtlCmd {
    static constexpr uint32_t ID = 0x212;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(sizeof(MsgThrtlCmdUsr) == sizeof(MsgThrtlCmd));
struct MsgThrtlCmdUlc : public MsgThrtlCmd {
    static constexpr uint32_t ID = 0x222;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(sizeof(MsgThrtlCmdUlc) == sizeof(MsgThrtlCmd));
struct MsgThrtlReport1 {
    static constexpr uint32_t ID = 0x102;
    static constexpr size_t PERIOD_MIN = 10;
    static constexpr size_t PERIOD_MS  = 20;
    static constexpr size_t PERIOD_MAX = 20;
    static constexpr size_t TIMEOUT_MS = 100;
    typedef MsgThrtlCmd::CmdType CmdType;
    uint16_t input :12; // 0.025 %, 4095=unknown
    uint16_t :1;
    uint8_t yield_request :1; // Request brakes to yield to throttle
    uint8_t limiting_value :1;
    uint8_t limiting_rate :1;
    uint16_t cmd :12; // 0.025 %
    CmdType cmd_type :4;
    uint16_t output :12; // 0.025 %, 4095=unknown
    uint8_t external_control :1;
    uint8_t override_active :1;
    uint8_t override_other :1;
    uint8_t override_latched :1;
    uint8_t ready :1;
    uint8_t enabled :1;
    uint8_t fault :1;
    uint8_t timeout :1;
    uint8_t bad_crc :1;
    uint8_t bad_rc :1;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setPercent(float in_pc, float cmd_pc, float out_pc) {
        cmd_type = CmdType::Percent;
        if (std::isfinite(in_pc)) {
            input = std::clamp<float>(in_pc / 0.025f, 0, (UINT16_MAX >> 4) - 1);
        } else {
            input = UINT16_MAX >> 4;
        }
        if (std::isfinite(cmd_pc)) {
            cmd = std::clamp<float>(cmd_pc / 0.025f, 0, (UINT16_MAX >> 4) - 1);
        } else {
            cmd = UINT16_MAX >> 4;
        }
        if (std::isfinite(out_pc)) {
            output = std::clamp<float>(out_pc / 0.025f, 0, (UINT16_MAX >> 4) - 1);
        } else {
            output = UINT16_MAX >> 4;
        }
    }
    void setPedalRaw(float in_pc, float cmd_pc, float out_pc) {
        setPercent(in_pc, cmd_pc, out_pc);
        cmd_type = CmdType::PedalRaw;
    }
    void setPercentU16(uint16_t in_pc, uint16_t cmd_pc, uint16_t out_pc) {
        cmd_type = CmdType::Percent;
        constexpr uint16_t MAX = 100 / 0.025;
        input  = (in_pc  * MAX) / UINT16_MAX;
        cmd    = (cmd_pc * MAX) / UINT16_MAX;
        output = (out_pc * MAX) / UINT16_MAX;
    }
    void setPedalRawU16(uint16_t in_pc, uint16_t cmd_pc, uint16_t out_pc) {
        setPercentU16(in_pc, cmd_pc, out_pc);
        cmd_type = CmdType::PedalRaw;
    }
    void getPercent(float &in_pc, float &cmd_pc, float &out_pc) const {
        if (input != UINT16_MAX >> 4) {
            in_pc = input * 0.025f;
        } else {
            in_pc = NAN;
        }
        if (cmd != UINT16_MAX >> 4) {
            cmd_pc = cmd * 0.025f;
        } else {
            cmd_pc = NAN;
        }
        if (output != UINT16_MAX >> 4) {
            out_pc = output * 0.025f;
        } else {
            out_pc = NAN;
        }
    }
    float getPercentInput() const {
        if (input != UINT16_MAX >> 4) {
            return input * 0.025f;
        } else {
            return NAN;
        }
    }
    uint16_t getPercentInputU16() const {
        if (input != UINT16_MAX >> 4) {
            constexpr uint16_t MAX = 100 / 0.025;
            return std::min((input << 16) / MAX, UINT16_MAX - 1);
        } else {
            return UINT16_MAX;
        }
    }
    float getPercentCmd() const {
        if (cmd != UINT16_MAX >> 4) {
            return cmd * 0.025f;
        } else {
            return NAN;
        }
    }
    uint16_t getPercentCmdU16() const {
        if (cmd != UINT16_MAX >> 4) {
            constexpr uint16_t MAX = 100 / 0.025;
            return std::min((cmd << 16) / MAX, UINT16_MAX - 1);
        } else {
            return UINT16_MAX;
        }
    }
    float getPercentOutput() const {
        if (output != UINT16_MAX >> 4) {
            return output * 0.025f;
        } else {
            return NAN;
        }
    }
    uint16_t getPercentOutputU16() const {
        if (output != UINT16_MAX >> 4) {
            constexpr uint16_t MAX = 100 / 0.025;
            return std::min((output << 16) / MAX, UINT16_MAX - 1);
        } else {
            return UINT16_MAX;
        }
    }
    bool inputDominant() const {
        if (input != UINT16_MAX >> 4 && output != UINT16_MAX >> 4) {
            constexpr uint16_t THRESH = 2 / 0.025; // 2%
            return input > THRESH && input + THRESH > output;
        }
        return false;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgThrtlReport1));
struct MsgThrtlReport2 {
    static constexpr uint32_t ID = 0x302;
    static constexpr size_t PERIOD_MS = 200;
    static constexpr size_t TIMEOUT_MS = 1000;
    uint8_t degraded :1;
    uint8_t degraded_cmd_type :1;
    uint8_t degraded_comms :1;
    uint8_t degraded_internal :1;
    uint8_t degraded_vehicle :1;
    uint8_t degraded_sensor :1;
    uint8_t :1;
    uint8_t :1;
    uint8_t fault_power :1;
    uint8_t fault_comms :1;
    uint8_t fault_internal :1;
    uint8_t fault_vehicle :1;
    uint8_t fault_sensor :1;
    uint8_t :1;
    uint8_t usb_connected :1;
    uint8_t hardware_disable :1;
    uint8_t :8;
    uint8_t :8;
    uint8_t :8;
    uint16_t limit_value :10; // 0.1 %, 1023=unlimited
    uint8_t ready_to_calibrate :1;
    CmdSrc cmd_src :3;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        limit_value = UINT16_MAX >> 6;
        rc = save;
    }
    void setLimitValuePcU16(uint16_t pc, bool valid) {
        if (valid) {
            constexpr uint16_t MAX = 100 / 0.1;
            limit_value = (pc  * MAX) / UINT16_MAX;
        } else {
            limit_value = UINT16_MAX >> 6; // Unlimited
        }
    }
    float getLimitValuePc() const {
        if (limit_value != UINT16_MAX >> 6) {
            return limit_value * 0.1f;
        }
        return INFINITY; // Unlimited
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgThrtlReport2));
struct MsgThrtlReport3 {
    static constexpr uint32_t ID = 0x312;
    static constexpr size_t PERIOD_MS = 1000;
    static constexpr size_t TIMEOUT_MS = 3500;
    uint8_t degraded_comms_dbw :1;
    uint8_t degraded_comms_dbw_gateway :1;
    uint8_t degraded_comms_dbw_steer :1;
    uint8_t degraded_comms_dbw_brake :1;
    uint8_t degraded_comms_dbw_gear :1;
    uint8_t :1;
    uint8_t degraded_control_performance :1;
    uint8_t degraded_param_mismatch :1;
    uint8_t degraded_vehicle_speed :1;
    uint8_t degraded_aped_feedback :1;
    uint8_t degraded_actuator_pedal_sensor :1;
    uint8_t :5;
    uint8_t :7;
    uint8_t degraded_calibration :1;
    uint8_t fault_comms_dbw :1;
    uint8_t fault_comms_dbw_gateway :1;
    uint8_t fault_comms_dbw_steer :1;
    uint8_t fault_comms_dbw_brake :1;
    uint8_t fault_comms_dbw_gear :1;
    uint8_t :3;
    uint8_t fault_vehicle_speed :1;
    uint8_t fault_aped_sensor_1 :1;
    uint8_t fault_aped_sensor_2 :1;
    uint8_t fault_aped_sensor_mismatch :1;
    uint8_t fault_actuator_pedal_sensor :1;
    uint8_t :3;
    uint8_t :8;
    uint8_t :1;
    uint8_t fault_actuator_config :1;
    uint8_t :2;
    uint8_t fault_control_performance :1;
    uint8_t fault_param_mismatch :1;
    uint8_t fault_param_limits :1;
    uint8_t fault_calibration :1;
    uint8_t crc;
    void reset() {
        memset(this, 0x00, sizeof(*this));
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(8 == sizeof(MsgThrtlReport3));
struct MsgThrtlParamHash {
    static constexpr uint32_t ID = 0x332;
    static constexpr size_t PERIOD_MS = 5000;
    static constexpr size_t TIMEOUT_MS = 17500;
    uint32_t hash;
};
static_assert(4 == sizeof(MsgThrtlParamHash));

struct MsgGearCmd {
    static constexpr size_t TIMEOUT_MS = 0; // Event based
    Gear cmd :4;
    GearManual cmd_manual :4;
    uint8_t :8;
    uint8_t :3;
    uint8_t return_to_park :1;
    uint8_t :4;
    uint8_t crc;
    void reset() {
        memset(this, 0x00, sizeof(*this));
    }
};
static_assert(4 == sizeof(MsgGearCmd));
struct MsgGearCmdRmt : public MsgGearCmd {
    static constexpr uint32_t ID = 0x203;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(sizeof(MsgGearCmdRmt) == sizeof(MsgGearCmd));
struct MsgGearCmdUsr : public MsgGearCmd {
    static constexpr uint32_t ID = 0x213;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(sizeof(MsgGearCmdUsr) == sizeof(MsgGearCmd));
struct MsgGearCmdUlc : public MsgGearCmd {
    static constexpr uint32_t ID = 0x223;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(sizeof(MsgGearCmdUlc) == sizeof(MsgGearCmd));
struct MsgGearReport1 {
    static constexpr uint32_t ID = 0x103;
    static constexpr size_t PERIOD_MIN =  20;
    static constexpr size_t PERIOD_MS  = 100;
    static constexpr size_t PERIOD_MAX = 100;
    static constexpr size_t TIMEOUT_MS = 350;
    enum class Reject : uint8_t {
        None = 0,            // Not rejected
        Fault = 1,           // System in fault state
        Unsupported = 2,     // Unsupported gear command
        ShiftInProgress = 3, // Shift in progress
        Override = 4,        // Override on brake, throttle, or steering
        BrakeHold = 5,       // Brake hold time depleted, stay in park
        VehicleSpeed = 6,    // Excessive vehicle speed
        Vehicle = 7,         // Rejected by vehicle (try pressing the brakes)
        ShiftOutOfPark = 8,  // Shift out of park condition not met
        Startup = 9,         // System initializing
    };
    Gear gear :4;
    Gear cmd :4;
    Gear driver :4;
    Reject reject :4;
    GearManual gear_manual :4;
    GearManual cmd_manual :4;
    uint8_t :8;
    uint8_t :8;
    uint8_t power_latched :1;
    uint8_t reject_new :1;
    uint8_t shift_in_progress :1;
    uint8_t :1;
    uint8_t external_control :1;
    uint8_t override_active :1;
    uint8_t override_other :1;
    uint8_t :1; // override_latched
    uint8_t ready :1;
    uint8_t :1; // enabled
    uint8_t fault :1;
    uint8_t :1; // timeout
    uint8_t bad_crc :1;
    uint8_t :1; // bad_rc
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgGearReport1));
struct MsgGearReport2 {
    static constexpr uint32_t ID = 0x303;
    static constexpr size_t PERIOD_MS = 200;
    static constexpr size_t TIMEOUT_MS = 1000;
    uint8_t degraded :1;
    uint8_t degraded_cmd_type :1;
    uint8_t degraded_comms :1;
    uint8_t degraded_internal :1;
    uint8_t degraded_vehicle :1;
    uint8_t degraded_actuator :1;
    uint8_t :1;
    uint8_t :1;
    uint8_t fault_power :1;
    uint8_t fault_comms :1;
    uint8_t fault_internal :1;
    uint8_t fault_vehicle :1;
    uint8_t fault_actuator :1;
    uint8_t :1;
    uint8_t usb_connected :1;
    uint8_t :1;
    uint8_t actuator_temp; // 1 degC, -40 to 214 degC
    uint8_t :8;
    uint8_t :8;
    uint8_t :7;
    uint8_t req_brake_release :1;
    uint8_t support_cmd_manual :1;
    uint8_t ready_to_calibrate :1;
    uint8_t req_brake_cal :1;
    CmdSrc cmd_src :3;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        actuator_temp = UINT8_MAX;
        rc = save;
    }
    void setActuatorTempDegC(float deg_c) {
        if (std::isfinite(deg_c)) {
            actuator_temp = std::clamp<float>(deg_c + 40, 0, UINT8_MAX - 1);
        } else {
            actuator_temp = UINT8_MAX;
        }
    }
    void setActuatorTempDegC(int deg_c) {
        actuator_temp = std::clamp<int>(deg_c + 40, 0, UINT8_MAX - 1);
    }
    bool actuatorTempValid() const {
        return actuator_temp != UINT8_MAX;
    }
    float actuatorTempDegC() const {
        if (actuatorTempValid()) {
            return actuator_temp - 40;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgGearReport2));
struct MsgGearReport3 {
    static constexpr uint32_t ID = 0x313;
    static constexpr size_t PERIOD_MS = 1000;
    static constexpr size_t TIMEOUT_MS = 3500;
    uint8_t degraded_comms_dbw :1;
    uint8_t degraded_comms_dbw_gateway :1;
    uint8_t degraded_comms_dbw_steer :1;
    uint8_t degraded_comms_dbw_brake :1;
    uint8_t degraded_comms_dbw_thrtl :1;
    uint8_t :1;
    uint8_t degraded_control_performance :1;
    uint8_t degraded_param_mismatch :1;
    uint8_t degraded_comms_vehicle :1;
    uint8_t degraded_comms_vehicle_1 :1;
    uint8_t degraded_comms_vehicle_2 :1;
    uint8_t :1;
    uint8_t degraded_comms_actuator :1;
    uint8_t degraded_comms_actuator_1 :1;
    uint8_t degraded_comms_actuator_2 :1;
    uint8_t :1;
    uint8_t degraded_vehicle_speed :1;
    uint8_t degraded_gear_mismatch :1;
    uint8_t degraded_stuck_in_neutral :1;
    uint8_t :2;
    uint8_t degraded_actuator_warm :1;
    uint8_t degraded_power :1;
    uint8_t degraded_calibration :1;
    uint8_t fault_comms_dbw :1;
    uint8_t fault_comms_dbw_gateway :1;
    uint8_t fault_comms_dbw_steer :1;
    uint8_t fault_comms_dbw_brake :1;
    uint8_t fault_comms_dbw_thrtl :1;
    uint8_t :3;
    uint8_t fault_comms_vehicle :1;
    uint8_t fault_comms_vehicle_1 :1;
    uint8_t fault_comms_vehicle_2 :1;
    uint8_t :1;
    uint8_t fault_comms_actuator :1;
    uint8_t fault_comms_actuator_1 :1;
    uint8_t fault_comms_actuator_2 :1;
    uint8_t :1;
    uint8_t fault_vehicle_speed :1;
    uint8_t :7;
    uint8_t :1;
    uint8_t fault_actuator_config :1;
    uint8_t :1;
    uint8_t fault_actuator_hot :1;
    uint8_t :1;
    uint8_t fault_param_mismatch :1;
    uint8_t :1;
    uint8_t fault_calibration :1;
    uint8_t crc;
    void reset() {
        memset(this, 0x00, sizeof(*this));
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(8 == sizeof(MsgGearReport3));
struct MsgGearParamHash {
    static constexpr uint32_t ID = 0x333;
    static constexpr size_t PERIOD_MS = 5000;
    static constexpr size_t TIMEOUT_MS = 17500;
    uint32_t hash;
};
static_assert(4 == sizeof(MsgGearParamHash));

struct MsgMonitorCmd {
    static constexpr uint32_t ID = 0x215;
    static constexpr size_t TIMEOUT_MS = 250;
    enum class CmdType : uint8_t {
        None = 0,
        ActivateTestFault = 1,
        ClearTestFault = 2,
    };
    CmdType cmd_type :2;
    uint8_t :6;
    uint8_t crc;
    void reset() {
        memset(this, 0x00, sizeof(*this));
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(2 == sizeof(MsgMonitorCmd));
struct MsgMonitorReport1 {
    static constexpr uint32_t ID = 0x105;
    static constexpr size_t PERIOD_MIN = 20;
    static constexpr size_t PERIOD_MS  = 100;
    static constexpr size_t PERIOD_MAX = 100;
    static constexpr size_t TIMEOUT_MS = 250;
    enum class Fault : uint8_t {
        Unknown = 0,
        None = 1,
        Fault = 2,
    };
    static constexpr Fault mergeFaults(Fault a, Fault b) {
        if (a == Fault::Fault || b == Fault::Fault) {
            return Fault::Fault;
        }
        if (a == Fault::Unknown || b == Fault::Unknown) {
            return Fault::Unknown;
        }
        return Fault::None;
    }
    bool fault :1;
    bool shutoff :1;
    bool shutoff_on_motion :1;
    bool stationary :1;
    uint8_t :1;
    uint8_t usb_connected :1;
    Fault fault_test :2;   // Test fault to verify shutoff action
    Fault fault_system :2; // Any fault related to system enable/disable
    Fault fault_steer :2;  // Any fault related to steer control
    Fault fault_brake :2;  // Any fault related to brake control
    Fault fault_thrtl :2;  // Any fault related to throttle control
    Fault fault_gear :2;   // Any fault related to gear control
    Fault fault_ulc :2;    // Any fault related to the ULC
    uint8_t :2;
    Fault fault_vehicle_velocity :2; // Vehicle velocity measurement mismatch with OEM
    uint8_t steer_cmd_match_oem :1;
    uint8_t steer_cmd_match_dbw :1;
    uint8_t brake_cmd_match_oem :1;
    uint8_t brake_cmd_match_dbw :1;
    uint8_t thrtl_cmd_match_oem :1;
    uint8_t thrtl_cmd_match_dbw :1;
    uint8_t gear_cmd_match_oem :1;
    uint8_t gear_cmd_match_dbw :1;
    uint8_t :4;
    uint8_t rc :4;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(6 == sizeof(MsgMonitorReport1));
struct MsgMonitorReport2 {
    static constexpr uint32_t ID = 0x305;
    static constexpr size_t PERIOD_MS = 1000;
    static constexpr size_t TIMEOUT_MS = 3500;
    using Fault = MsgMonitorReport1::Fault;
    Fault fault_steer_feedback :2; // Steering wheel angle measurement mismatch with OEM
    Fault fault_steer_input :2;    // Steering column torque measurement mismatch with OEM
    Fault fault_steer_param :2;    // Steering parameter mismatch with DBW
    Fault fault_steer_limit :2;    // Steering limit calculation mismatch with DBW
    Fault fault_steer_override :2; // Steering override calculation mismatch with DBW
    Fault fault_steer_cmd :2;      // Steering actuator command mismatch with OEM and DBW
    Fault fault_steer_cmd_rate :2; // Steering actuator command rate faster than DBW and limit
    Fault fault_steer_cmd_en :2;   // Steering actuator command without matching DBW command enable
    Fault fault_steer_cmd_sys :2;  // Steering actuator command with DBW system disabled
    Fault fault_steer_cmd_ovr :2;  // Steering actuator command with override
    uint8_t :4;
    Fault fault_brake_feedback :2; // Brake actuator output torque/pressure measurement mismatch with OEM
    Fault fault_brake_input :2;    // Brake pedal input torque/pressure measurement mismatch with OEM
    Fault fault_brake_param :2;    // Brake parameter mismatch with DBW
    Fault fault_brake_limit :2;    // Brake limit calculation mismatch with DBW
    Fault fault_brake_override :2; // Brake override calculation mismatch with DBW
    Fault fault_brake_cmd :2;      // Brake actuator command mismatch with OEM and DBW
    Fault fault_brake_cmd_ulc :2;  // Brake command generated by ULC without matching ULC command
    Fault fault_brake_cmd_en :2;   // Brake actuator command without matching DBW command enable
    Fault fault_brake_cmd_sys :2;  // Brake actuator command with DBW system disabled
    Fault fault_brake_cmd_ovr :2;  // Brake actuator command with override
    uint8_t :4;
    uint8_t :4;
    uint8_t rc :4;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgMonitorReport2));
struct MsgMonitorReport3 {
    static constexpr uint32_t ID = 0x315;
    static constexpr size_t PERIOD_MS = 1000;
    static constexpr size_t TIMEOUT_MS = 3500;
    using Fault = MsgMonitorReport1::Fault;
    Fault fault_thrtl_feedback :2;  // Accelerator pedal output measurement mismatch with OEM
    Fault fault_thrtl_input :2;     // Accelerator pedal input measurement mismatch with OEM
    Fault fault_thrtl_param :2;     // Throttle parameter mismatch with DBW
    Fault fault_thrtl_limit :2;     // Throttle limit calculation mismatch with DBW
    Fault fault_thrtl_override :2;  // Throttle override calculation mismatch with DBW
    Fault fault_thrtl_cmd :2;       // Throttle actuator command mismatch with OEM and DBW
    Fault fault_thrtl_cmd_ulc :2;   // Throttle command generated by ULC without matching ULC command
    Fault fault_thrtl_cmd_en :2;    // Throttle actuator command without matching DBW command enable
    Fault fault_thrtl_cmd_sys :2;   // Throttle actuator command with DBW system disabled
    Fault fault_thrtl_cmd_ovr :2;   // Throttle actuator command with override
    uint8_t :4;
    Fault fault_gear_feedback :2;   // Transmission gear measurement mismatch with OEM
    Fault fault_gear_input :2;      // Gear input selection measurement mismatch with OEM
    Fault fault_gear_param :2;      // Gear parameter mismatch with DBW
    Fault fault_gear_override :2;   // Gear override calculation mismatch with DBW
    Fault fault_gear_cmd :2;        // Gear actuator command mismatch with OEM and DBW
    Fault fault_gear_cmd_ulc :2;    // Gear command generated by ULC without matching ULC command
    uint8_t :4;
    uint8_t :2;
    Fault fault_system_usb :2;      // Steer, brake, or throttle actuator command with USB connected
    Fault fault_system_mode :2;     // System dynamic mode mismatch with DBW
    Fault fault_system_config :2;   // Module config crosscheck failure
    Fault fault_system_firmware :2; // Module firmware mismatch with DBW
    Fault fault_system_param :2;    // System parameter mismatch with DBW
    uint8_t rc :4;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgMonitorReport3));
struct MsgMonitorThrtl {
    static constexpr uint32_t ID = 0x2A7;
    static constexpr size_t PERIOD_MIN = 10;
    static constexpr size_t PERIOD_MS  = 20;
    static constexpr size_t PERIOD_MAX = 20;
    static constexpr size_t TIMEOUT_MS = 100;
    uint16_t pedal_pc :12; // 0.025 %
    Quality pedal_qf :2;
    Quality offset_qf :2;
    uint8_t :4;
    uint8_t rc :4;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setPercent(float percent, Quality quality, Quality offset_quality) {
        pedal_pc = std::clamp<float>(percent / 0.025f, 0, UINT16_MAX >> 4);
        pedal_qf = quality;
        offset_qf = offset_quality;
    }
    void setPercentU16(uint16_t percent, Quality quality, Quality offset_quality) {
        constexpr uint16_t MAX = 100 / 0.025;
        pedal_pc = (percent  * MAX) / UINT16_MAX;
        pedal_qf = quality;
        offset_qf = offset_quality;
    }
    float getPercent() const {
        return pedal_pc * 0.025f;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(4 == sizeof(MsgMonitorThrtl));
struct MsgMonitorSteerRateDebug {
    static constexpr uint32_t ID = 0x3F0;
    static constexpr size_t PERIOD_MIN =   8;
    static constexpr size_t PERIOD_MS  =  20;
    static constexpr size_t PERIOD_MAX =  50;
    static constexpr size_t TIMEOUT_MS = 250;
    int16_t angle_cmd; // 0.1 deg
    int16_t angle_cmd_rate_calc :13; // 0.5 deg/s
    uint16_t angle_cmd_rate_limit :11; // 0.5 deg/s
    uint8_t stamp_ms;
    uint8_t rate_limit_exceeded :1;
    uint8_t :5;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        angle_cmd = INT16_MIN;
        angle_cmd_rate_calc = INT16_MIN >> 3;
        angle_cmd_rate_limit = UINT16_MAX >> 5;
        rc = save;
    }
    void setAngleCmdDeg(float deg) {
        if (std::isfinite(deg)) {
            angle_cmd = std::clamp<float>(std::round(deg * 10), -INT16_MAX, INT16_MAX);
        } else {
            angle_cmd = INT16_MIN;
        }
    }
    bool angleCmdValid() const {
        return angle_cmd != INT16_MIN;
    }
    float angleCmdDeg() const {
        if (angleCmdValid()) {
            return angle_cmd * 0.1f;
        }
        return NAN;
    }
    void setAngleCmdRateCalcDegS(float deg_s) {
        if (std::isfinite(deg_s)) {
            angle_cmd_rate_calc = std::clamp<float>(std::round(deg_s * 2), -(INT16_MAX >> 3), INT16_MAX >> 3);
        } else {
            angle_cmd_rate_calc = INT16_MIN >> 3;
        }
    }
    bool angleCmdRateCalcValid() const {
        return angle_cmd_rate_calc != INT16_MIN >> 3;
    }
    float angleCmdRateCalcDegS() const {
        if (angleCmdRateCalcValid()) {
            return angle_cmd_rate_calc * 0.5f;
        }
        return NAN;
    }
    void setAngleCmdRateLimitDegS(float deg_s) {
        if (std::isfinite(deg_s)) {
            angle_cmd_rate_limit = std::clamp<float>(std::round(deg_s * 2), 0, (UINT16_MAX >> 5) - 1);
        } else {
            angle_cmd_rate_limit = UINT16_MAX >> 5;
        }
    }
    bool angleCmdRateLimitValid() const {
        return angle_cmd_rate_limit != UINT16_MAX >> 5;
    }
    float angleCmdRateLimitDegS() const {
        if (angleCmdRateLimitValid()) {
            return angle_cmd_rate_limit * 0.5f;
        }
        return INFINITY;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgMonitorSteerRateDebug));

struct MsgSystemCmd {
    static constexpr uint32_t ID = 0x216;
    static constexpr size_t TIMEOUT_MS = 100;
    enum class Cmd : uint8_t {
        None = 0,
        Enable = 1,
        Disable = 2,
        DynamicPartial = 3,
        DynamicAllOrNone = 4,
    };
    Cmd cmd :3;
    uint8_t :1;
    uint8_t rc :4;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(2 == sizeof(MsgSystemCmd));
struct MsgSystemReport {
    static constexpr uint32_t ID = 0x106;
    static constexpr size_t PERIOD_MIN = 10;
    static constexpr size_t PERIOD_MS  = 100;
    static constexpr size_t PERIOD_MAX = 100;
    static constexpr size_t TIMEOUT_MS = 350;
    enum class State : uint8_t {
        Manual = 0, // Not ready
        Ready  = 1,
        Active = 2,
        Fault  = 7,
    };
    enum class DynamicMode : uint8_t {
        None = 0,
        Partial = 1,
        AllOrNone = 2,
    };
    enum class ReasonNotReady : uint8_t {
        None                   = 0x00,
        MissingReportSteer     = 0x10,
        MissingReportBrake     = 0x11,
        MissingReportThrtl     = 0x12,
        MissingReportGear      = 0x13,
        FaultSteer             = 0x18,
        FaultBrake             = 0x19,
        FaultThrtl             = 0x1A,
        FaultGear              = 0x1B,
        BadCrcRcCmdSteer       = 0x1C,
        BadCrcRcCmdBrake       = 0x1D,
        BadCrcRcCmdThrtl       = 0x1E,
        BadCrcCmdGear          = 0x1F,
        OverrideActiveSteer    = 0x20,
        OverrideActiveBrake    = 0x21,
        OverrideActiveThrtl    = 0x22,
        OverrideActiveGear     = 0x23,
        OverrideLatchedSteer   = 0x24,
        OverrideLatchedBrake   = 0x25,
        OverrideLatchedThrtl   = 0x26,
        OverrideOtherSteer     = 0x28,
        OverrideOtherBrake     = 0x29,
        OverrideOtherThrtl     = 0x2A,
        OverrideOtherGear      = 0x2B,
        HardwareDisableSteer   = 0x2C,
        HardwareDisableBrake   = 0x2D,
        HardwareDisableThrtl   = 0x2E,
        NotReadySteer          = 0x30,
        NotReadyBrake          = 0x31,
        NotReadyThrtl          = 0x32,
        MissingCmdAll          = 0x37,
        MissingCmdSteer        = 0x38,
        MissingCmdBrake        = 0x39,
        MissingCmdThrtl        = 0x3A,
        MonFwMismatchGateway   = 0x90,
        MonFwMismatchSteer     = 0x91,
        MonFwMismatchBrake     = 0x92,
        MonFwMismatchThrtl     = 0x93,
        MonFwMismatchShift     = 0x94,
        MonCfgMismatchGateway  = 0x98,
        MonCfgMismatchSteer    = 0x99,
        MonCfgMismatchBrake    = 0x9A,
        MonCfgMismatchThrtl    = 0x9B,
        MonCfgMismatchShift    = 0x9C,
        LockoutVehicleVelocity = 0xA0,
        LockoutVehicleAccel    = 0xA1,
        LockoutGearReverse     = 0xA2,
        NotEnableCmdSteer      = 0xC0,
        NotEnableCmdBrake      = 0xC1,
        NotEnableCmdThrtl      = 0xC2,
        DriverSeatBelt         = 0xE0,
        DriverDoor             = 0xE1,
        UsbDenySteer           = 0xE8,
        UsbDenyBrake           = 0xE9,
        UsbDenyThrtl           = 0xEA,
        UsbDenyGear            = 0xEB,
        SystemReengageDelay    = 0xF8,
        SystemDynamicModeNone  = 0xF9,
        SystemLockout          = 0xFA,
        SystemDisabled         = 0xFE,
        Unknown                = 0xFF,
    };
    enum class ReasonDisengage : uint8_t {
        None                   = 0x00,
        PowerCycle             = 0x01,
        LockoutVehicleVelocity = 0x10,
        LockoutVehicleAccel    = 0x11,
        LockoutGearReverse     = 0x12,
        SteerCmdDisengage      = 0x21,
        SteerCmdInvalidCrc     = 0x22,
        SteerCmdInvalidRc      = 0x23,
        SteerCmdTimeout        = 0x24,
        SteerRptFault          = 0x25,
        SteerRptOverride       = 0x26,
        SteerRptDisengage      = 0x27,
        SteerRptHwDisable      = 0x28,
        SteerRptTimeout        = 0x29,
        SteerRptUsbConnected   = 0x2A,
        BrakeCmdDisengage      = 0x41,
        BrakeCmdInvalidCrc     = 0x42,
        BrakeCmdInvalidRc      = 0x43,
        BrakeCmdTimeout        = 0x44,
        BrakeRptFault          = 0x45,
        BrakeRptOverride       = 0x46,
        BrakeRptDisengage      = 0x47,
        BrakeRptHwDisable      = 0x48,
        BrakeRptTimeout        = 0x49,
        BrakeRptUsbConnected   = 0x4A,
        ThrtlCmdDisengage      = 0x61,
        ThrtlCmdInvalidCrc     = 0x62,
        ThrtlCmdInvalidRc      = 0x63,
        ThrtlCmdTimeout        = 0x64,
        ThrtlRptFault          = 0x65,
        ThrtlRptOverride       = 0x66,
        ThrtlRptDisengage      = 0x67,
        ThrtlRptHwDisable      = 0x68,
        ThrtlRptTimeout        = 0x69,
        ThrtlRptUsbConnected   = 0x6A,
        GearRptFault           = 0x85,
        GearRptOverride        = 0x86,
        GearRptTimeout         = 0x89,
        GearRptUsbConnected    = 0x8A,
        ExternalBrake          = 0xA0,
        DriverSeatBelt         = 0xB0,
        DriverDoor             = 0xB1,
        ShiftOutOfParkReject   = 0xB8,
        SystemDisableCmd       = 0xC0,
        SystemDisableBtn       = 0xC1,
        SystemEngageTimeout    = 0xC4,
        MonFwMismatchGateway   = 0xD0,
        MonFwMismatchSteer     = 0xD1,
        MonFwMismatchBrake     = 0xD2,
        MonFwMismatchThrtl     = 0xD3,
        MonFwMismatchShift     = 0xD4,
        MonCfgMismatchGateway  = 0xD8,
        MonCfgMismatchSteer    = 0xD9,
        MonCfgMismatchBrake    = 0xDA,
        MonCfgMismatchThrtl    = 0xDB,
        MonCfgMismatchShift    = 0xDC,
        Unknown                = 0xFF,
    };
    static constexpr const char * systemSyncModeToString(SystemSyncMode x, DynamicMode y) {
        switch (x) {
            case SystemSyncMode::None:             return "None";
            case SystemSyncMode::Disengages:       return "Disengages";
            case SystemSyncMode::AllOrNone:        return "AllOrNone";
            case SystemSyncMode::AllOrNoneWithBtn: return "AllOrNoneWithBtn";
            case SystemSyncMode::Partial:          return "Partial";
            case SystemSyncMode::PartialWithBtn:   return "PartialWithBtn";
            case SystemSyncMode::Dynamic:
                switch (y) {
                    case DynamicMode::None:      return "Dynamic: None";
                    case DynamicMode::Partial:   return "Dynamic: Partial";
                    case DynamicMode::AllOrNone: return "Dynamic: AllOrNone";
                }
                return "Dynamic: Unknown";
            case SystemSyncMode::DynamicWithBtn:
                switch (y) {
                    case DynamicMode::None:      return "DynamicWithBtn: None";
                    case DynamicMode::Partial:   return "DynamicWithBtn: Partial";
                    case DynamicMode::AllOrNone: return "DynamicWithBtn: AllOrNone";
                }
                return "DynamicWithBtn: Unknown";
        }
        return "Unknown";
    }
    static constexpr const char * reasonToString(ReasonNotReady x) {
        switch (x) {
            case ReasonNotReady::None:                   return "";
            case ReasonNotReady::MissingReportSteer:     return "MissingReportSteer";
            case ReasonNotReady::MissingReportBrake:     return "MissingReportBrake";
            case ReasonNotReady::MissingReportThrtl:     return "MissingReportThrtl";
            case ReasonNotReady::MissingReportGear:      return "MissingReportGear";
            case ReasonNotReady::FaultSteer:             return "FaultSteer";
            case ReasonNotReady::FaultBrake:             return "FaultBrake";
            case ReasonNotReady::FaultThrtl:             return "FaultThrtl";
            case ReasonNotReady::FaultGear:              return "FaultGear";
            case ReasonNotReady::BadCrcRcCmdSteer:       return "BadCrcRcCmdSteer";
            case ReasonNotReady::BadCrcRcCmdBrake:       return "BadCrcRcCmdBrake";
            case ReasonNotReady::BadCrcRcCmdThrtl:       return "BadCrcRcCmdThrtl";
            case ReasonNotReady::BadCrcCmdGear:          return "BadCrcCmdGear";
            case ReasonNotReady::OverrideActiveSteer:    return "OverrideActiveSteer";
            case ReasonNotReady::OverrideActiveBrake:    return "OverrideActiveBrake";
            case ReasonNotReady::OverrideActiveThrtl:    return "OverrideActiveThrtl";
            case ReasonNotReady::OverrideActiveGear:     return "OverrideActiveGear";
            case ReasonNotReady::OverrideLatchedSteer:   return "OverrideLatchedSteer";
            case ReasonNotReady::OverrideLatchedBrake:   return "OverrideLatchedBrake";
            case ReasonNotReady::OverrideLatchedThrtl:   return "OverrideLatchedThrtl";
            case ReasonNotReady::OverrideOtherSteer:     return "OverrideOtherSteer";
            case ReasonNotReady::OverrideOtherBrake:     return "OverrideOtherBrake";
            case ReasonNotReady::OverrideOtherThrtl:     return "OverrideOtherThrtl";
            case ReasonNotReady::OverrideOtherGear:      return "OverrideOtherGear";
            case ReasonNotReady::HardwareDisableSteer:   return "HardwareDisableSteer";
            case ReasonNotReady::HardwareDisableBrake:   return "HardwareDisableBrake";
            case ReasonNotReady::HardwareDisableThrtl:   return "HardwareDisableThrtl";
            case ReasonNotReady::NotReadySteer:          return "NotReadySteer";
            case ReasonNotReady::NotReadyBrake:          return "NotReadyBrake";
            case ReasonNotReady::NotReadyThrtl:          return "NotReadyThrtl";
            case ReasonNotReady::MissingCmdAll:          return "MissingCmdAll";
            case ReasonNotReady::MissingCmdSteer:        return "MissingCmdSteer";
            case ReasonNotReady::MissingCmdBrake:        return "MissingCmdBrake";
            case ReasonNotReady::MissingCmdThrtl:        return "MissingCmdThrtl";
            case ReasonNotReady::LockoutVehicleVelocity: return "LockoutVehicleVelocity";
            case ReasonNotReady::LockoutVehicleAccel:    return "LockoutVehicleAccel";
            case ReasonNotReady::LockoutGearReverse:     return "LockoutGearReverse";
            case ReasonNotReady::NotEnableCmdSteer:      return "NotEnableCmdSteer";
            case ReasonNotReady::NotEnableCmdBrake:      return "NotEnableCmdBrake";
            case ReasonNotReady::NotEnableCmdThrtl:      return "NotEnableCmdThrtl";
            case ReasonNotReady::DriverSeatBelt:         return "DriverSeatBelt";
            case ReasonNotReady::DriverDoor:             return "DriverDoor";
            case ReasonNotReady::UsbDenySteer:           return "UsbDenySteer";
            case ReasonNotReady::UsbDenyBrake:           return "UsbDenyBrake";
            case ReasonNotReady::UsbDenyThrtl:           return "UsbDenyThrtl";
            case ReasonNotReady::UsbDenyGear:            return "UsbDenyGear";
            case ReasonNotReady::SystemReengageDelay:    return "SystemReengageDelay";
            case ReasonNotReady::SystemDynamicModeNone:  return "SystemDynamicModeNone";
            case ReasonNotReady::SystemLockout:          return "SystemLockout";
            case ReasonNotReady::SystemDisabled:         return "SystemDisabled";
            case ReasonNotReady::MonFwMismatchGateway:   return "MonFwMismatchGateway";
            case ReasonNotReady::MonFwMismatchSteer:     return "MonFwMismatchSteer";
            case ReasonNotReady::MonFwMismatchBrake:     return "MonFwMismatchBrake";
            case ReasonNotReady::MonFwMismatchThrtl:     return "MonFwMismatchThrtl";
            case ReasonNotReady::MonFwMismatchShift:     return "MonFwMismatchShift";
            case ReasonNotReady::MonCfgMismatchGateway:  return "MonCfgMismatchGateway";
            case ReasonNotReady::MonCfgMismatchSteer:    return "MonCfgMismatchSteer";
            case ReasonNotReady::MonCfgMismatchBrake:    return "MonCfgMismatchBrake";
            case ReasonNotReady::MonCfgMismatchThrtl:    return "MonCfgMismatchThrtl";
            case ReasonNotReady::MonCfgMismatchShift:    return "MonCfgMismatchShift";
            case ReasonNotReady::Unknown:                return "Unknown";
        }
        return "Unknown";
    }
    static constexpr const char * reasonToString(ReasonDisengage x) {
        switch (x) {
            case ReasonDisengage::None:                   return "";
            case ReasonDisengage::PowerCycle:             return "PowerCycle";
            case ReasonDisengage::LockoutVehicleVelocity: return "LockoutVehicleVelocity";
            case ReasonDisengage::LockoutVehicleAccel:    return "LockoutVehicleAccel";
            case ReasonDisengage::LockoutGearReverse:     return "LockoutGearReverse";
            case ReasonDisengage::SteerCmdDisengage:      return "SteerCmdDisengage";
            case ReasonDisengage::SteerCmdInvalidCrc:     return "SteerCmdInvalidCrc";
            case ReasonDisengage::SteerCmdInvalidRc:      return "SteerCmdInvalidRc";
            case ReasonDisengage::SteerCmdTimeout:        return "SteerCmdTimeout";
            case ReasonDisengage::SteerRptFault:          return "SteerRptFault";
            case ReasonDisengage::SteerRptOverride:       return "SteerRptOverride";
            case ReasonDisengage::SteerRptDisengage:      return "SteerRptDisengage";
            case ReasonDisengage::SteerRptHwDisable:      return "SteerRptHwDisable";
            case ReasonDisengage::SteerRptTimeout:        return "SteerRptTimeout";
            case ReasonDisengage::SteerRptUsbConnected:   return "SteerRptUsbConnected";
            case ReasonDisengage::BrakeCmdDisengage:      return "BrakeCmdDisengage";
            case ReasonDisengage::BrakeCmdInvalidCrc:     return "BrakeCmdInvalidCrc";
            case ReasonDisengage::BrakeCmdInvalidRc:      return "BrakeCmdInvalidRc";
            case ReasonDisengage::BrakeCmdTimeout:        return "BrakeCmdTimeout";
            case ReasonDisengage::BrakeRptFault:          return "BrakeRptFault";
            case ReasonDisengage::BrakeRptOverride:       return "BrakeRptOverride";
            case ReasonDisengage::BrakeRptDisengage:      return "BrakeRptDisengage";
            case ReasonDisengage::BrakeRptHwDisable:      return "BrakeRptHwDisable";
            case ReasonDisengage::BrakeRptTimeout:        return "BrakeRptTimeout";
            case ReasonDisengage::BrakeRptUsbConnected:   return "BrakeRptUsbConnected";
            case ReasonDisengage::ThrtlCmdDisengage:      return "ThrtlCmdDisengage";
            case ReasonDisengage::ThrtlCmdInvalidCrc:     return "ThrtlCmdInvalidCrc";
            case ReasonDisengage::ThrtlCmdInvalidRc:      return "ThrtlCmdInvalidRc";
            case ReasonDisengage::ThrtlCmdTimeout:        return "ThrtlCmdTimeout";
            case ReasonDisengage::ThrtlRptFault:          return "ThrtlRptFault";
            case ReasonDisengage::ThrtlRptOverride:       return "ThrtlRptOverride";
            case ReasonDisengage::ThrtlRptDisengage:      return "ThrtlRptDisengage";
            case ReasonDisengage::ThrtlRptHwDisable:      return "ThrtlRptHwDisable";
            case ReasonDisengage::ThrtlRptTimeout:        return "ThrtlRptTimeout";
            case ReasonDisengage::ThrtlRptUsbConnected:   return "ThrtlRptUsbConnected";
            case ReasonDisengage::GearRptFault:           return "GearRptFault";
            case ReasonDisengage::GearRptOverride:        return "GearRptOverride";
            case ReasonDisengage::GearRptTimeout:         return "GearRptTimeout";
            case ReasonDisengage::GearRptUsbConnected:    return "GearRptUsbConnected";
            case ReasonDisengage::ExternalBrake:          return "ExternalBrake";
            case ReasonDisengage::DriverSeatBelt:         return "DriverSeatBelt";
            case ReasonDisengage::DriverDoor:             return "DriverDoor";
            case ReasonDisengage::ShiftOutOfParkReject:   return "ShiftOutOfParkReject";
            case ReasonDisengage::SystemDisableCmd:       return "SystemDisableCmd";
            case ReasonDisengage::SystemDisableBtn:       return "SystemDisableBtn";
            case ReasonDisengage::SystemEngageTimeout:    return "SystemEngageTimeout";
            case ReasonDisengage::MonFwMismatchGateway:   return "MonFwMismatchGateway";
            case ReasonDisengage::MonFwMismatchSteer:     return "MonFwMismatchSteer";
            case ReasonDisengage::MonFwMismatchBrake:     return "MonFwMismatchBrake";
            case ReasonDisengage::MonFwMismatchThrtl:     return "MonFwMismatchThrtl";
            case ReasonDisengage::MonFwMismatchShift:     return "MonFwMismatchShift";
            case ReasonDisengage::MonCfgMismatchGateway:  return "MonCfgMismatchGateway";
            case ReasonDisengage::MonCfgMismatchSteer:    return "MonCfgMismatchSteer";
            case ReasonDisengage::MonCfgMismatchBrake:    return "MonCfgMismatchBrake";
            case ReasonDisengage::MonCfgMismatchThrtl:    return "MonCfgMismatchThrtl";
            case ReasonDisengage::MonCfgMismatchShift:    return "MonCfgMismatchShift";
            case ReasonDisengage::Unknown:                return "Unknown";
        }
        return "Unknown";
    }
    uint8_t inhibit :1; // Inhibit control for steer/brake/throttle/gear
    uint8_t validate_cmd_crc_rc :1; // Parameter ValidateCmdCrcRc value
    SystemSyncMode system_sync_mode :3; // Parameter SystemSyncMode value
    uint8_t btn_enable :1;
    uint8_t btn_disable :1;
    uint8_t :1;
    ReasonDisengage reason_disengage;
    ReasonNotReady reason_not_ready;
    uint16_t time_phase :10; // Milliseconds 0-999, 0x3FF for unknown
    State state :3;
    DynamicMode dynamic_mode :2;
    uint8_t :1;
    uint8_t :6;
    uint8_t lockout :1;
    uint8_t override :1; // Any steer/brake/throttle/gear override
    uint8_t ready :1; // All steer/brake/throttle ready, and gear not faulted
    uint8_t enabled :1; // All steer/brake/throttle enabled, and gear not faulted (or any steer/brake/throttle enabled for Mode>=AllOrNone)
    uint8_t fault :1; // Any steer/brake/throttle/gear fault
    uint8_t /*timeout*/ :1;
    uint8_t bad_crc :1; // Invalid CRC in MsgSystemCmd
    uint8_t bad_rc :1; // Invalid rolling counter in MsgSystemCmd
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        time_phase = UINT16_MAX >> 6;
        rc = save;
    }
    void reset(const MsgSystemReport& previous) {
        memset(this, 0x00, sizeof(*this));
        time_phase = previous.time_phase;
        rc = previous.rc;
    }
    void setTimePhaseMs(size_t ms) {
        time_phase = ms % 1000;
    }
    bool timePhaseValid() const {
        return time_phase != UINT16_MAX >> 6;
    }
    size_t timePhaseMs() const {
        if (timePhaseValid()) {
            return time_phase;
        }
        return SIZE_MAX;
    }
    bool needsUpdate(const MsgSystemReport& previous) const {
        // Check for changes and ignore CRC
        return memcmp(this, &previous, offsetof(typeof(*this), crc)) != 0;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgSystemReport));
struct MsgSystemParamHash {
    static constexpr uint32_t ID = 0x336;
    static constexpr size_t PERIOD_MS = 5000;
    static constexpr size_t TIMEOUT_MS = 17500;
    uint32_t hash;
};
static_assert(4 == sizeof(MsgSystemParamHash));

struct MsgVehicleVelocity {
    static constexpr uint32_t ID = 0x107;
    static constexpr size_t PERIOD_MIN =  8;
    static constexpr size_t PERIOD_MS  = 20;
    static constexpr size_t PERIOD_MAX = 50;
    static constexpr size_t TIMEOUT_MS = 200;
    enum class DirSrc : uint8_t {
        None = 0,   // Direction unknown
        PRNDL = 1,  // Transmission reverse gear sets negative direction
        Sensor = 2, // Explicit wheel speed/direction sensors
    };
    int16_t veh_vel_brk;  // 0.01 kph, measured by brakes
    int16_t veh_vel_prpl; // 0.01 kph, measured by propulsion
    uint8_t :8;
    uint8_t :8;
    DirSrc dir_src :2;
    uint8_t :4;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        veh_vel_brk = INT16_MIN;
        veh_vel_prpl = INT16_MIN;
        rc = save;
    }
    void setVelocityBrkKph(float kph) {
        if (std::isfinite(kph)) {
            veh_vel_brk = std::clamp<float>(kph * 100, -INT16_MAX, INT16_MAX);
        } else {
            veh_vel_brk = INT16_MIN;
        }
    }
    bool velocityBrkValid() const {
        return veh_vel_brk != INT16_MIN;
    }
    int16_t velocityBrkKphx100() const {
        return veh_vel_brk;
    }
    float velocityBrkKph() const {
        if (velocityBrkValid()) {
            return veh_vel_brk * 0.01f;
        }
        return NAN; // Invalid
    }
    float velocityBrkMps() const {
        if (velocityBrkValid()) {
            return veh_vel_brk * (0.01f / 3.6f);
        }
        return NAN; // Invalid
    }
    void setVelocityPrplKph(float kph) {
        if (std::isfinite(kph)) {
            veh_vel_prpl = std::clamp<float>(kph * 100, -INT16_MAX, INT16_MAX);
        } else {
            veh_vel_prpl = INT16_MIN;
        }
    }
    bool velocityPrplValid() const {
        return veh_vel_prpl != INT16_MIN;
    }
    int16_t velocityPrplKphx100() const {
        return veh_vel_prpl;
    }
    float velocityPrplKph() const {
        if (velocityPrplValid()) {
            return veh_vel_prpl * 0.01f;
        }
        return NAN; // Invalid
    }
    float velocityPrplMps() const {
        if (velocityPrplValid()) {
            return veh_vel_prpl * (0.01f / 3.6f);
        }
        return NAN; // Invalid
    }
    bool velocityValid() const {
        return veh_vel_brk  != INT16_MIN
            || veh_vel_prpl != INT16_MIN;
    }
    int16_t velocityKphx100() const {
        if (veh_vel_brk != INT16_MIN) {
            return veh_vel_brk;
        }
        if (veh_vel_prpl != INT16_MIN) {
            return veh_vel_prpl;
        }
        return INT16_MIN; // Invalid
    }
    float velocityKph() const {
        if (veh_vel_brk != INT16_MIN) {
            return veh_vel_brk * 0.01f;
        }
        if (veh_vel_prpl != INT16_MIN) {
            return veh_vel_prpl * 0.01f;
        }
        return NAN; // Invalid
    }
    float velocityMps() const {
        if (veh_vel_brk != INT16_MIN) {
            return veh_vel_brk * (0.01f / 3.6f);
        }
        if (veh_vel_prpl != INT16_MIN) {
            return veh_vel_prpl * (0.01f / 3.6f);
        }
        return NAN; // Invalid
    }
    bool velocityZero() const {
        if (veh_vel_brk == INT16_MIN) {
            return veh_vel_prpl == 0;
        }
        if (veh_vel_prpl == INT16_MIN) {
            return veh_vel_brk == 0;
        }
        return veh_vel_brk  == 0
            && veh_vel_prpl == 0;
    }
    uint16_t speedKphx100() const {
        if (veh_vel_brk != INT16_MIN) {
            return std::abs(veh_vel_brk);
        }
        if (veh_vel_prpl != INT16_MIN) {
            return std::abs(veh_vel_prpl);
        }
        return UINT16_MAX; // Invalid
    }
    float speedKph() const {
        return std::abs(velocityKph());
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgVehicleVelocity));

struct MsgThrtlOffset {
    static constexpr uint32_t ID = 0x10F;
    static constexpr size_t PERIOD_MIN =   10;
    static constexpr size_t PERIOD_MS  =  500;
    static constexpr size_t PERIOD_MAX =  500;
    static constexpr size_t TIMEOUT_MS = 1750;
    int16_t offset_raw :12; // 0.0125 %
    Quality offset_qf :2;
    uint8_t :2;
    uint8_t :4;
    uint8_t rc :4;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        offset_qf = Quality::NoData;
        rc = save;
    }
    void setOffset(float percent, Quality quality) {
        offset_raw = std::clamp<float>(std::round(percent / 0.0125f), -(INT16_MAX >> 4), INT16_MAX >> 4);
        offset_qf = std::isnan(percent) ? Quality::NoData : quality;
    }
    void setOffsetI16(int16_t percent, Quality quality) {
        constexpr uint16_t MAX = 100 / 0.0125;
        int32_t round = percent >= 0 ? UINT16_MAX/2 : -UINT16_MAX/2;
        offset_raw = std::clamp<int32_t>(((percent * MAX) + round) / UINT16_MAX, -(INT16_MAX >> 4), INT16_MAX >> 4);
        offset_qf = quality;
    }
    bool offsetValid() const {
        return offset_qf == Quality::Ok
            || offset_qf == Quality::Partial;
    }
    float offsetPercent() const {
        return offset_raw * 0.0125f;
    }
    int16_t offsetI16() const {
        constexpr uint16_t MAX = 100 / 0.0125;
        return (offset_raw << 16) / MAX;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(4 == sizeof(MsgThrtlOffset));

struct MsgThrtlInfo {
    static constexpr uint32_t ID = 0x109;
    static constexpr size_t PERIOD_MIN =  8;
    static constexpr size_t PERIOD_MS  = 10;
    static constexpr size_t PERIOD_MAX = 25;
    static constexpr size_t TIMEOUT_MS = 200;
    uint16_t accel_pedal_pc :12; // 0.025 %, 0x3FF=unknown
    Quality accel_pedal_qf :2;
    OnePedalMode one_pedal_drive :2;
    uint16_t engine_rpm; // 0.25 RPM, 0xFFFF=unknown
    uint8_t engine_throttle_valve_pc; // 0.4 %, 0xFF=unknown
    uint8_t :4;
    DriveMode drive_mode :4;
    uint8_t :6;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        accel_pedal_qf = Quality::NoData;
        accel_pedal_pc = UINT16_MAX >> 4;
        one_pedal_drive = OnePedalMode::Unknown;
        engine_rpm = UINT16_MAX;
        engine_throttle_valve_pc = UINT8_MAX;
        rc = save;
    }
    void setAccelPedalPercent(float pc) {
        if (std::isfinite(pc)) {
            accel_pedal_pc = std::clamp<float>(pc / 0.025f, 0, (UINT16_MAX >> 4) - 1);
        } else {
            accel_pedal_pc = UINT16_MAX >> 4;
        }
    }
    bool accelPedalPercentValid() const {
        return accel_pedal_pc != UINT16_MAX >> 4;
    }
    bool accelPedalZero() const {
        switch (accel_pedal_qf) {
            case Quality::Ok:
            case Quality::Partial:
                return accel_pedal_pc == 0;
            case Quality::NoData:
            case Quality::Fault:
            default:
                return false;
        }
    }
    float accelPedalPercent() const {
        if (accelPedalPercentValid()) {
            return accel_pedal_pc * 0.025f;
        }
        return NAN;
    }
    uint16_t accelPedalPercentU16() const {
        if (accelPedalPercentValid()) {
            constexpr uint16_t MAX = 100 / 0.025;
            if (accel_pedal_pc < MAX) {
                return (accel_pedal_pc * UINT16_MAX) / MAX;
            }
            return UINT16_MAX;
        }
        return 0;
    }
    void setEngineRpmx4(uint16_t rpm_x4) {
        engine_rpm = rpm_x4;
    }
    void setEngineRpm(float rpm) {
        if (std::isfinite(rpm)) {
            engine_rpm = std::clamp<float>(rpm * 4, 0, UINT16_MAX - 1);
        } else {
            engine_rpm = UINT16_MAX;
        }
    }
    bool engineRpmValid() const {
        return engine_rpm != UINT16_MAX;
    }
    bool engineRpmZero() const {
        return engine_rpm == 0;
    }
    float engineRpm() const {
        if (engineRpmValid()) {
            return engine_rpm * 0.25f;
        }
        return NAN;
    }
    void setEngineThrottleValvePercent(float pc) {
        if (std::isfinite(pc)) {
            engine_throttle_valve_pc = std::clamp<float>(pc / 0.4f, 0, UINT8_MAX - 1);
        } else {
            engine_throttle_valve_pc = UINT8_MAX;
        }
    }
    bool engineThrottleValvePercentValid() const {
        return engine_throttle_valve_pc != UINT8_MAX;
    }
    float engineThrottleValvePercent() const {
        if (engineThrottleValvePercentValid()) {
            return engine_throttle_valve_pc * 0.4f;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgThrtlInfo));

struct MsgBrakeInfo {
    static constexpr uint32_t ID = 0x10A;
    static constexpr size_t PERIOD_MIN =  8;
    static constexpr size_t PERIOD_MS  = 10;
    static constexpr size_t PERIOD_MAX = 25;
    static constexpr size_t TIMEOUT_MS = 200;
    uint16_t brake_torque_pedal :13; // 4 Nm, 0x1FFF for unknown
    Quality brake_pedal_qf :2;
    uint8_t :1;
    uint16_t brake_torque_request :13; // 4 Nm, 0x1FFF for unknown
    uint8_t abs_active :1;
    uint8_t abs_enabled :1;
    uint8_t esc_active :1;
    uint16_t brake_torque_actual :13; // 4 Nm, 0x1FFF for unknown
    uint8_t esc_enabled :1;
    uint8_t trac_active :1;
    uint8_t trac_enabled :1;
    uint8_t brake_vacuum :6; // 0.016 bar, 0x3F for unknown
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        brake_pedal_qf = Quality::NoData;
        brake_torque_pedal = UINT16_MAX >> 3;
        brake_torque_request = UINT16_MAX >> 3;
        brake_torque_actual = UINT16_MAX >> 3;
        brake_vacuum = UINT8_MAX >> 2;
        rc = save;
    }
    void setBrakeTorquePedalNm(uint16_t nm)   { brake_torque_pedal   = setBrakeTorqueNm(nm); }
    void setBrakeTorquePedalNm(float nm)      { brake_torque_pedal   = setBrakeTorqueNm(nm); }
    void setBrakeTorqueRequestNm(uint16_t nm) { brake_torque_request = setBrakeTorqueNm(nm); }
    void setBrakeTorqueRequestNm(float nm)    { brake_torque_request = setBrakeTorqueNm(nm); }
    void setBrakeTorqueActualNm(uint16_t nm)  { brake_torque_actual  = setBrakeTorqueNm(nm); }
    void setBrakeTorqueActualNm(float nm)     { brake_torque_actual  = setBrakeTorqueNm(nm); }
    bool brakeTorquePedalValid() const { return brakeTorqueValid(brake_torque_pedal); }
    bool brakeTorqueRequestValid() const { return brakeTorqueValid(brake_torque_request); }
    bool brakeTorqueActualValid() const { return brakeTorqueValid(brake_torque_actual); }
    uint16_t brakeTorquePedalNmU16() const { return brakeTorqueNmU16(brake_torque_pedal); }
    uint16_t brakeTorqueRequestNmU16() const { return brakeTorqueNmU16(brake_torque_request); }
    uint16_t brakeTorqueActualNmU16() const { return brakeTorqueNmU16(brake_torque_actual); }
    float brakeTorquePedalNm() const { return brakeTorqueNm(brake_torque_pedal); }
    float brakeTorqueRequestNm() const { return brakeTorqueNm(brake_torque_request); }
    float brakeTorqueActualNm() const { return brakeTorqueNm(brake_torque_actual); }
    void setBrakeVacuumBarX1000(uint16_t mbar) {
        if (mbar != UINT16_MAX) {
            brake_vacuum = std::clamp<uint16_t>(mbar / 16, 0, (UINT8_MAX >> 2) - 1);
        } else {
            brake_vacuum = UINT8_MAX >> 2;
        }
    }
    bool brakeVacuumValid() const {
        return brake_vacuum != UINT8_MAX >> 2;
    }
    uint16_t brakeVacuumBarX1000() const {
        return brakeVacuumValid() ? brake_vacuum * 16 : UINT16_MAX;
    }
    float brakeVacuumBar() const {
        return brakeVacuumValid() ? brake_vacuum * 16e-3f : NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
private:
    static uint16_t setBrakeTorqueNm(uint16_t torque) {
        if (torque != UINT16_MAX) {
            return std::clamp<uint16_t>(torque / 4, 0, (UINT16_MAX >> 3) - 1);
        } else {
            return UINT16_MAX >> 3;
        }
    }
    static uint16_t setBrakeTorqueNm(float torque) {
        if (std::isfinite(torque)) {
            return std::clamp<float>(torque / 4, 0, (UINT16_MAX >> 3) - 1);
        } else {
            return UINT16_MAX >> 3;
        }
    }
    static bool brakeTorqueValid(uint16_t torque) {
        return torque != UINT16_MAX >> 3;
    }
    static uint16_t brakeTorqueNmU16(uint16_t torque) {
        if (brakeTorqueValid(torque)) {
            return torque * 4;
        }
        return UINT16_MAX;
    }
    static float brakeTorqueNm(uint16_t torque) {
        if (brakeTorqueValid(torque)) {
            return torque * 4;
        }
        return NAN;
    }
};
static_assert(8 == sizeof(MsgBrakeInfo));

struct MsgBrakeDual {
    static constexpr uint32_t ID = 0x2AC;
    static constexpr size_t PERIOD_MIN =   15;
    static constexpr size_t PERIOD_MS  =  500;
    static constexpr size_t PERIOD_MAX =  500;
    static constexpr size_t TIMEOUT_MS = 1750;
    uint16_t pressure_in_1  :12; // 0.05 bar
    uint16_t pressure_in_2  :12; // 0.05 bar
    uint16_t pressure_out_1 :12; // 0.05 bar
    uint16_t pressure_out_2 :12; // 0.05 bar
    uint8_t :6;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        pressure_in_1 = UINT16_MAX >> 4;
        pressure_in_2 = UINT16_MAX >> 4;
        pressure_out_1 = UINT16_MAX >> 4;
        pressure_out_2 = UINT16_MAX >> 4;
        rc = save;
    }
    void setPressureIn1Bar(float bar) {
        if (std::isfinite(bar)) {
            pressure_in_1 = std::clamp<float>(std::round(bar / 0.05f), 0, (UINT16_MAX >> 4) - 1);
        } else {
            pressure_in_1 = UINT16_MAX >> 4;
        }
    }
    void setPressureIn2Bar(float bar) {
        if (std::isfinite(bar)) {
            pressure_in_2 = std::clamp<float>(std::round(bar / 0.05f), 0, (UINT16_MAX >> 4) - 1);
        } else {
            pressure_in_2 = UINT16_MAX >> 4;
        }
    }
    void setPressureOut1Bar(float bar) {
        if (std::isfinite(bar)) {
            pressure_out_1 = std::clamp<float>(std::round(bar / 0.05f), 0, (UINT16_MAX >> 4) - 1);
        } else {
            pressure_out_1 = UINT16_MAX >> 4;
        }
    }
    void setPressureOut2Bar(float bar) {
        if (std::isfinite(bar)) {
            pressure_out_2 = std::clamp<float>(std::round(bar / 0.05f), 0, (UINT16_MAX >> 4) - 1);
        } else {
            pressure_out_2 = UINT16_MAX >> 4;
        }
    }
    float pressureIn1Bar() const {
        if (pressure_in_1 != UINT16_MAX >> 4) {
            return pressure_in_1 * 0.05f;
        }
        return NAN;
    }
    float pressureIn2Bar() const {
        if (pressure_in_2 != UINT16_MAX >> 4) {
            return pressure_in_2 * 0.05f;
        }
        return NAN;
    }
    float pressureOut1Bar() const {
        if (pressure_out_1 != UINT16_MAX >> 4) {
            return pressure_out_1 * 0.05f;
        }
        return NAN;
    }
    float pressureOut2Bar() const {
        if (pressure_out_2 != UINT16_MAX >> 4) {
            return pressure_out_2 * 0.05f;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgBrakeDual));

struct MsgBrakeAir {
    static constexpr uint32_t ID = 0x2AD;
    static constexpr size_t PERIOD_MS  = 200;
    static constexpr size_t TIMEOUT_MS = 700;
    uint8_t supply_pressure_1;    // 0.1 bar
    uint8_t supply_pressure_2;    // 0.1 bar
    uint8_t supply_pressure_pbrk; // 0.1 bar
    uint8_t pbrk_pressure_in;     // 0.1 bar
    uint8_t pbrk_pressure_out;    // 0.1 bar
    PrkBrkStat parking_brake_in :2;
    PrkBrkStat parking_brake_out :2;
    uint8_t :4;
    uint8_t degraded_air_supply_1 :1;
    uint8_t degraded_air_supply_2 :1;
    uint8_t degraded_air_supply_pbrk :1;
    uint8_t :3;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        supply_pressure_1 = UINT8_MAX;
        supply_pressure_2 = UINT8_MAX;
        supply_pressure_pbrk = UINT8_MAX;
        pbrk_pressure_in = UINT8_MAX;
        pbrk_pressure_out = UINT8_MAX;
        rc = save;
    }
    float supplyPressure1Bar() const {
        if (supply_pressure_1 != UINT8_MAX) {
            return supply_pressure_1 * 0.1f;
        }
        return NAN;
    }
    float supplyPressure2Bar() const {
        if (supply_pressure_2 != UINT8_MAX) {
            return supply_pressure_2 * 0.1f;
        }
        return NAN;
    }
    float supplyPressurePbrkBar() const {
        if (supply_pressure_pbrk != UINT8_MAX) {
            return supply_pressure_pbrk * 0.1f;
        }
        return NAN;
    }
    float pbrkPressureInBar() const {
        if (pbrk_pressure_in != UINT8_MAX) {
            return pbrk_pressure_in * 0.1f;
        }
        return NAN;
    }
    float pbrkPressureOutBar() const {
        if (pbrk_pressure_out != UINT8_MAX) {
            return pbrk_pressure_out * 0.1f;
        }
        return NAN;
    }
    void setSupplyPressure1Bar(float bar) {
        if (std::isfinite(bar)) {
            supply_pressure_1 = std::clamp<float>(bar / 0.1f, 0, UINT8_MAX - 1);
        } else {
            supply_pressure_1 = UINT8_MAX;
        }
    }
    void setSupplyPressure2Bar(float bar) {
        if (std::isfinite(bar)) {
            supply_pressure_2 = std::clamp<float>(bar / 0.1f, 0, UINT8_MAX - 1);
        } else {
            supply_pressure_2 = UINT8_MAX;
        }
    }
    void setSupplyPressurePbrkBar(float bar) {
        if (std::isfinite(bar)) {
            supply_pressure_pbrk = std::clamp<float>(bar / 0.1f, 0, UINT8_MAX - 1);
        } else {
            supply_pressure_pbrk = UINT8_MAX;
        }
    }
    void setPbrkPressureInBar(float bar) {
        if (std::isfinite(bar)) {
            pbrk_pressure_in = std::clamp<float>(bar / 0.1f, 0, UINT8_MAX - 1);
        } else {
            pbrk_pressure_in = UINT8_MAX;
        }
    }
    void setPbrkPressureOutBar(float bar) {
        if (std::isfinite(bar)) {
            pbrk_pressure_out = std::clamp<float>(bar / 0.1f, 0, UINT8_MAX - 1);
        } else {
            pbrk_pressure_out = UINT8_MAX;
        }
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgBrakeAir));

struct MsgPropulsionInfo {
    static constexpr uint32_t ID = 0x10B;
    static constexpr size_t PERIOD_MIN = 8;
    static constexpr size_t PERIOD_MS  = 20;
    static constexpr size_t PERIOD_MAX = 30;
    static constexpr size_t TIMEOUT_MS = 200;
    enum class Oem : uint8_t {
        Unknown = 0,
        Ford = 1,
        Polaris = 2,
        Reserved3 = 3,
    };
    enum class GearNumber : uint8_t {
        Unknown =   0, // Unknown
        Drive01 =   1, //  1st (Drive)
        Drive02 =   2, //  2nd (Drive)
        Drive03 =   3, //  3rd (Drive)
        Drive04 =   4, //  4th (Drive)
        Drive05 =   5, //  5th (Drive)
        Drive06 =   6, //  6th (Drive)
        Drive07 =   7, //  7th (Drive)
        Drive08 =   8, //  8th (Drive)
        Drive09 =   9, //  9th (Drive)
        Drive10 =  10, // 10th (Drive)
        Reverse1 = 11, // 1st (Reverse)
        Reverse2 = 12, // 2nd (Reverse)
        Neutral =  14, // Neutral (N)
        Park     = 15, // Park (P)
    };
    enum class Bool : uint8_t {
        Unknown = 0,
        False = 1,
        True = 2,
        Error = 3,
    };
    union {
        struct {
            int16_t propulsion_torque_request; // 4 Nm
            int16_t propulsion_torque_actual;  // 4 Nm
            uint8_t :8;
            GearNumber gear_num_target :4;
            GearNumber gear_num_actual :4;
        } ford;
        struct {
            int16_t engine_torque_request; // 0.25 Nm
            int16_t engine_torque_actual;  // 0.25 Nm
            uint16_t trans_ratio :12; // 0.01
            Bool torque_limiting :2;
            Bool limp_home :2;
        } polaris;
        struct {
            int8_t engine_torque_request_pc; // 1 %
            int8_t engine_torque_actual_pc;  // 1 %
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
            GearNumber gear_num_target :4;
            GearNumber gear_num_actual :4;
        } reserved3;
    };
    Oem oem :3;
    uint8_t :3;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setFordSignals(int32_t request_nm, int32_t actual_nm, GearNumber gear_num_target, GearNumber gear_num_actual) {
        oem = Oem::Ford;
        if (request_nm != INT32_MIN) {
            ford.propulsion_torque_request = std::clamp<int32_t>(request_nm / 4, -INT16_MAX, INT16_MAX);
        } else {
            ford.propulsion_torque_request = INT16_MIN;
        }
        if (actual_nm != INT32_MIN) {
            ford.propulsion_torque_actual = std::clamp<int32_t>(actual_nm / 4, -INT16_MAX, INT16_MAX);
        } else {
            ford.propulsion_torque_actual = INT16_MIN;
        }
        ford.gear_num_target = gear_num_target;
        ford.gear_num_actual = gear_num_actual;
    }
    void setPolarisSignals(float request_nm, float actual_nm, float ratio, Bool limiting, Bool limp_home) {
        oem = Oem::Polaris;
        if (std::isfinite(request_nm)) {
            polaris.engine_torque_request = std::clamp<float>(request_nm * 4, -INT16_MAX, INT16_MAX);
        } else {
            polaris.engine_torque_request = INT16_MIN;
        }
        if (std::isfinite(actual_nm)) {
            polaris.engine_torque_actual = std::clamp<float>(actual_nm * 4, -INT16_MAX, INT16_MAX);
        } else {
            polaris.engine_torque_actual = INT16_MIN;
        }
        if (std::isfinite(ratio)) {
            polaris.trans_ratio = std::clamp<float>(ratio * 100, 0, (UINT16_MAX >> 4) - 1);
        } else {
            polaris.trans_ratio = UINT16_MAX >> 4;
        }
        polaris.torque_limiting = limiting;
        polaris.limp_home = limp_home;
    }
    void setReserved3Signals(float request_pc, float actual_pc, GearNumber gear_num_target, GearNumber gear_num_actual) {
        oem = Oem::Reserved3;
        if (std::isfinite(request_pc)) {
            reserved3.engine_torque_request_pc = std::clamp<float>(request_pc, -INT8_MAX, INT8_MAX);
        } else {
            reserved3.engine_torque_request_pc = INT8_MIN;
        }
        if (std::isfinite(actual_pc)) {
            reserved3.engine_torque_actual_pc = std::clamp<float>(actual_pc, -INT8_MAX, INT8_MAX);
        } else {
            reserved3.engine_torque_actual_pc = INT8_MIN;
        }
        reserved3.gear_num_target = gear_num_target;
        reserved3.gear_num_actual = gear_num_actual;
    }
    bool propulsionTorqueRequestValid() const {
        return oem == Oem::Ford && ford.propulsion_torque_request != INT16_MIN;
    }
    float propulsionTorqueRequest() const {
        if (propulsionTorqueRequestValid()) {
            return ford.propulsion_torque_request * 4.0f;
        }
        return NAN;
    }
    bool propulsionTorqueActualValid() const {
        return oem == Oem::Ford && ford.propulsion_torque_actual != INT16_MIN;
    }
    float propulsionTorqueActual() const {
        if (propulsionTorqueActualValid()) {
            return ford.propulsion_torque_actual * 4.0f;
        }
        return NAN;
    }
    bool engineTorqueRequestValid() const {
        return oem == Oem::Polaris && polaris.engine_torque_request != INT16_MIN;
    }
    float engineTorqueRequest() const {
        if (engineTorqueRequestValid()) {
            return polaris.engine_torque_request * 0.25f;
        }
        return NAN;
    }
    bool engineTorqueActualValid() const {
        return oem == Oem::Polaris && polaris.engine_torque_actual != INT16_MIN;
    }
    float engineTorqueActual() const {
        if (engineTorqueActualValid()) {
            return polaris.engine_torque_actual * 0.25f;
        }
        return NAN;
    }
    bool transmissionRatioValid() const {
        return oem == Oem::Polaris && polaris.trans_ratio != UINT16_MAX >> 4;
    }
    float transmissionRatio() const {
        if (transmissionRatioValid()) {
            return polaris.trans_ratio * 0.01f;
        }
        return NAN;
    }
    bool engineTorqueRequestPcValid() const {
        return oem == Oem::Reserved3 && reserved3.engine_torque_request_pc != INT8_MIN;
    }
    float engineTorqueRequestPc() const {
        if (engineTorqueRequestPcValid()) {
            return reserved3.engine_torque_request_pc;
        }
        return NAN;
    }
    bool engineTorqueActualPcValid() const {
        return oem == Oem::Reserved3 && reserved3.engine_torque_actual_pc != INT8_MIN;
    }
    float engineTorqueActualPc() const {
        if (engineTorqueActualPcValid()) {
            return reserved3.engine_torque_actual_pc;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgPropulsionInfo));

struct MsgSteerOffset {
    static constexpr uint32_t ID = 0x10E;
    static constexpr size_t PERIOD_MIN =    8;
    static constexpr size_t PERIOD_MS  =  500;
    static constexpr size_t PERIOD_MAX =  500;
    static constexpr size_t TIMEOUT_MS = 1750;
    enum class OffsetType : uint8_t {
        Unknown = 0,
        Relative = 1,
        Absolute = 2,
        Internal = 3,
    };
    int16_t angle :15; // 0.1 deg, raw + offset
    uint8_t :1;
    int16_t angle_raw; // 0.1 deg, angle - offset
    int16_t angle_offset; // 0.1 deg, angle - raw
    OffsetType offset_type :2;
    uint8_t :4;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        angle = INT16_MIN >> 1;
        angle_raw = INT16_MIN;
        angle_offset = INT16_MIN;
        rc = save;
    }
    void setAngleDegX10(int32_t deg) {
        if ((INT16_MAX >> 1) >= deg && deg >= -(INT16_MAX >> 1)) {
            angle = deg;
        } else {
            angle = INT16_MIN >> 1;
        }
    }
    void setAngleDeg(float deg) {
        if (std::isfinite(deg)) {
            angle = std::clamp<float>(std::round(deg * 10), -(INT16_MAX >> 1), INT16_MAX >> 1);
        } else {
            angle = INT16_MIN >> 1;
        }
    }
    bool angleValid() const {
        return angle != INT16_MIN >> 1;
    }
    float angleDeg() const {
        if (angleValid()) {
            return angle * 0.1f;
        }
        return NAN;
    }
    void setAngleRawDegX10(int32_t deg) {
        if (INT16_MAX >= deg && deg >= -INT16_MAX) {
            angle_raw = deg;
        } else {
            angle_raw = INT16_MIN;
        }
    }
    void setAngleRawDeg(float deg) {
        deg = std::round(deg * 10);
        if (INT16_MAX >= deg && deg >= -INT16_MAX) {
            angle_raw = deg;
        } else {
            angle_raw = INT16_MIN;
        }
    }
    bool angleRawValid() const {
        return angle_raw != INT16_MIN;
    }
    float angleRawDeg() const {
        if (angleRawValid()) {
            return angle_raw * 0.1f;
        }
        return NAN;
    }
    void setAngleOffsetDegX10(int32_t deg) {
        if (INT16_MAX >= deg && deg >= -INT16_MAX) {
            angle_offset = deg;
        } else {
            angle_offset = INT16_MIN;
        }
    }
    void setAngleOffsetDeg(float deg) {
        deg = std::round(deg * 10);
        if (INT16_MAX >= deg && deg >= -INT16_MAX) {
            angle_offset = deg;
        } else {
            angle_offset = INT16_MIN;
        }
    }
    bool angleOffsetValid() const {
        return angle_offset != INT16_MIN;
    }
    float angleOffsetDeg() const {
        if (angleOffsetValid()) {
            return angle_offset * 0.1f;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgSteerOffset));

struct MsgSteerOffsetLegacy {
    static constexpr uint32_t ID = 0x10C;
    static constexpr size_t PERIOD_MIN =    8;
    static constexpr size_t PERIOD_MS  =  500;
    static constexpr size_t PERIOD_MAX =  500;
    static constexpr size_t TIMEOUT_MS = 1750;
    enum class OffsetType : uint8_t {
        Unknown = 0,
        Relative = 1,
        Absolute = 2,
        Internal = 3,
    };
    int16_t angle :14; // 0.1 deg, raw + offset
    uint8_t :2;
    int16_t angle_raw; // 0.1 deg, angle - offset
    int16_t angle_offset; // 0.1 deg, angle - raw
    OffsetType offset_type :2;
    uint8_t :4;
    uint8_t rc :2;
    uint8_t crc;
    static MsgSteerOffsetLegacy fromMsg(const MsgSteerOffset &msg) {
        MsgSteerOffsetLegacy legacy;
        memset(&legacy, 0x00, sizeof(legacy));
        if (msg.angleValid()) {
            legacy.angle = std::clamp<int16_t>(msg.angle, -(INT16_MAX >> 2), INT16_MAX >> 2);
        } else {
            legacy.angle = INT16_MIN >> 2;
        }
        legacy.angle_raw = msg.angle_raw;
        legacy.angle_offset = msg.angle_offset;
        legacy.offset_type = (OffsetType)msg.offset_type;
        legacy.rc = msg.rc;
        legacy.setCrc();
        if (!msg.validCrc()) {
            legacy.crc ^= 0xA5;
        }
        return legacy;
    }
    static MsgSteerOffset toMsg(const MsgSteerOffsetLegacy &legacy) {
        MsgSteerOffset msg;
        memset(&msg, 0x00, sizeof(msg));
        if (legacy.angleValid()) {
            msg.angle = legacy.angle;
        } else {
            msg.setAngleDeg(NAN);
        }
        msg.angle_raw = legacy.angle_raw;
        msg.angle_offset = legacy.angle_offset;
        msg.offset_type = (MsgSteerOffset::OffsetType)legacy.offset_type;
        msg.rc = legacy.rc;
        msg.setCrc();
        if (!legacy.validCrc()) {
            msg.crc ^= 0xA5;
        }
        return msg;
    }
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        angle = INT16_MIN >> 2;
        angle_raw = INT16_MIN;
        angle_offset = INT16_MIN;
        rc = save;
    }
    void setAngleDegX10(int32_t deg) {
        if ((INT16_MAX >> 2) >= deg && deg >= -(INT16_MAX >> 2)) {
            angle = deg;
        } else {
            angle = INT16_MIN >> 2;
        }
    }
    void setAngleDeg(float deg) {
        if (std::isfinite(deg)) {
            angle = std::clamp<float>(std::round(deg * 10), -(INT16_MAX >> 2), INT16_MAX >> 2);
        } else {
            angle = INT16_MIN >> 2;
        }
    }
    bool angleValid() const {
        return angle != INT16_MIN >> 2;
    }
    float angleDeg() const {
        if (angleValid()) {
            return angle * 0.1f;
        }
        return NAN;
    }
    void setAngleRawDegX10(int32_t deg) {
        if (INT16_MAX >= deg && deg >= -INT16_MAX) {
            angle_raw = deg;
        } else {
            angle_raw = INT16_MIN;
        }
    }
    void setAngleRawDeg(float deg) {
        deg = std::round(deg * 10);
        if (INT16_MAX >= deg && deg >= -INT16_MAX) {
            angle_raw = deg;
        } else {
            angle_raw = INT16_MIN;
        }
    }
    bool angleRawValid() const {
        return angle_raw != INT16_MIN;
    }
    float angleRawDeg() const {
        if (angleRawValid()) {
            return angle_raw * 0.1f;
        }
        return NAN;
    }
    void setAngleOffsetDegX10(int32_t deg) {
        if (INT16_MAX >= deg && deg >= -INT16_MAX) {
            angle_offset = deg;
        } else {
            angle_offset = INT16_MIN;
        }
    }
    void setAngleOffsetDeg(float deg) {
        deg = std::round(deg * 10);
        if (INT16_MAX >= deg && deg >= -INT16_MAX) {
            angle_offset = deg;
        } else {
            angle_offset = INT16_MIN;
        }
    }
    bool angleOffsetValid() const {
        return angle_offset != INT16_MIN;
    }
    float angleOffsetDeg() const {
        if (angleOffsetValid()) {
            return angle_offset * 0.1f;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgSteerOffsetLegacy));

struct MsgSteerInfo {
    static constexpr uint32_t ID = 0x10D;
    static constexpr size_t PERIOD_MIN =    8;
    static constexpr size_t PERIOD_MS  =  500;
    static constexpr size_t PERIOD_MAX =  500;
    static constexpr size_t TIMEOUT_MS = 1750;
    int16_t angle_rate :12;     // 1 deg/s, +-2047 deg/s
    int16_t angle_cmd_rate :12; // 1 deg/s, +-2047 deg/s
    int16_t actuator_current :12; // 0.1 A, +-204.7 A
    uint16_t override_torque_filtered :9;  // 0.03125 Nm
    uint16_t override_torque_threshold :9; // 0.03125 Nm
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        angle_rate = INT16_MIN >> 4;
        angle_cmd_rate = INT16_MIN >> 4;
        actuator_current = INT16_MIN >> 4;
        override_torque_filtered = UINT16_MAX >> 7;
        override_torque_threshold = UINT16_MAX >> 7;
        rc = save;
    }
    void setAngleRateDegS(float deg_s) {
        if (std::isfinite(deg_s)) {
            angle_rate = std::clamp<float>(std::round(deg_s), -(INT16_MAX >> 4), INT16_MAX >> 4);
        } else {
            angle_rate = INT16_MIN >> 4;
        }
    }
    bool angleRateValid() const {
        return angle_rate != INT16_MIN >> 4;
    }
    float angleRateDegS() const {
        if (angleRateValid()) {
            return angle_rate;
        }
        return NAN;
    }
    void setAngleCmdRateDegS(float deg_s) {
        if (std::isfinite(deg_s)) {
            angle_cmd_rate = std::clamp<float>(std::round(deg_s), -(INT16_MAX >> 4), INT16_MAX >> 4);
        } else {
            angle_cmd_rate = INT16_MIN >> 4;
        }
    }
    bool angleCmdRateValid() const {
        return angle_cmd_rate != INT16_MIN >> 4;
    }
    float angleCmdRateDegS() const {
        if (angleCmdRateValid()) {
            return angle_cmd_rate;
        }
        return NAN;
    }
    void setActuatorCurrentAmps(float amps) {
        if (std::isfinite(amps)) {
            actuator_current = std::clamp<float>(std::round(amps * 10), -(INT16_MAX >> 4), INT16_MAX >> 4);
        } else {
            actuator_current = INT16_MIN >> 4;
        }
    }
    bool actuatorCurrentValid() const {
        return actuator_current != INT16_MIN >> 4;
    }
    float actuatorCurrentAmps() const {
        if (actuatorCurrentValid()) {
            return actuator_current * 0.1f;
        }
        return NAN;
    }
    void setOverrideTorqueFilteredNm(float nm) {
        if (std::isfinite(nm)) {
            override_torque_filtered = std::clamp<float>(std::round(nm * 32), 0, (UINT16_MAX >> 7) - 1);
        } else {
            override_torque_filtered = UINT16_MAX >> 7;
        }
    }
    bool overrideTorqueFilteredValid() const {
        return override_torque_filtered != UINT16_MAX >> 7;
    }
    float overrideTorqueFilteredNm() const {
        if (overrideTorqueFilteredValid()) {
            return override_torque_filtered * 0.03125f;
        }
        return NAN;
    }
    void setOverrideTorqueThresholdNm(float nm) {
        if (std::isfinite(nm)) {
            override_torque_threshold = std::clamp<float>(std::round(nm * 32), 0, (UINT16_MAX >> 7) - 1);
        } else {
            override_torque_threshold = UINT16_MAX >> 7;
        }
    }
    bool overrideTorqueThresholdValid() const {
        return override_torque_threshold != UINT16_MAX >> 7;
    }
    float overrideTorqueThresholdNm() const {
        if (overrideTorqueThresholdValid()) {
            return override_torque_threshold * 0.03125f;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgSteerInfo));

struct MsgSteerTorqueOut {
    static constexpr uint32_t ID = 0x2B0;
    static constexpr size_t PERIOD_MIN =    8;
    static constexpr size_t PERIOD_MS  =  500;
    static constexpr size_t PERIOD_MAX =  500;
    static constexpr size_t TIMEOUT_MS = 1750;
    int16_t torque_out :12;  // 0.0078125 Nm, +-16 Nm
    int16_t torque_ctrl :12; // 0.0078125 Nm, +-16 Nm
    uint8_t :8;
    uint8_t :8;
    uint8_t :8;
    uint8_t :6;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        torque_out = INT16_MIN >> 4;
        torque_ctrl = INT16_MIN >> 4;
        rc = save;
    }
    void setTorqueOutNm(float nm) {
        if (std::isfinite(nm)) {
            torque_out = std::clamp<float>(std::round(nm * 128), -(INT16_MAX >> 4), INT16_MAX >> 4);
        } else {
            torque_out = INT16_MIN >> 4;
        }
    }
    bool torqueOutValid() const {
        return torque_out != INT16_MIN >> 4;
    }
    float torqueOutNm() const {
        if (torqueOutValid()) {
            return torque_out * 0.0078125f;
        }
        return NAN;
    }
    void setTorqueCtrlNm(float nm) {
        if (std::isfinite(nm)) {
            torque_ctrl = std::clamp<float>(std::round(nm * 128), -(INT16_MAX >> 4), INT16_MAX >> 4);
        } else {
            torque_ctrl = INT16_MIN >> 4;
        }
    }
    bool torqueCtrlValid() const {
        return torque_ctrl != INT16_MIN >> 4;
    }
    float torqueCtrlNm() const {
        if (torqueCtrlValid()) {
            return torque_ctrl * 0.0078125f;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgSteerTorqueOut));

struct MsgSteerAngleSensor {
    static constexpr uint32_t ID = 0x2B1;
    static constexpr size_t PERIOD_MS = 500;
    static constexpr size_t TIMEOUT_MS = 1750;
    int16_t angle_error; // 0.1 deg
    uint8_t :6;
    uint8_t rc :2;
    uint8_t crc;

    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        angle_error = INT16_MIN;
        rc = save;
    }
    void setAngleErrorDegX10(int32_t deg) {
        if (INT16_MAX >= deg && deg >= -INT16_MAX) {
            angle_error = deg;
        } else {
            angle_error = INT16_MIN;
        }
    }
    void setAngleErrorDeg(float deg) {
        deg = std::round(deg * 10);
        if (INT16_MAX >= deg && deg >= -INT16_MAX) {
            angle_error = deg;
        } else {
            angle_error = INT16_MIN;
        }
    }
    bool angleErrorValid() const {
        return angle_error != INT16_MIN;
    }
    float angleErrorDeg() const {
        if (angleErrorValid()) {
            return angle_error * 0.1f;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(4 == sizeof(MsgSteerAngleSensor));

struct MsgUlcCmd {
    static constexpr uint32_t ID = 0x284;
    static constexpr size_t PERIOD_MS = 20;
    static constexpr size_t TIMEOUT_MS = 100;
    enum class CmdType : uint8_t {
        None = 0,
        Velocity = 1, // 0.0025 m/s
        Accel = 2,    // 0.0005 m/s^2
    };
    enum class CoastDecel : uint8_t {
        UseBrakes = 0, // Use brakes to slow down
        NoBrakes = 1,  // Coast, don't use brakes
    };
    int16_t cmd; // Interpretation changes with cmd_type
    CmdType cmd_type :3;
    uint8_t :1;
    uint8_t enable :1;
    uint8_t clear :1;
    uint8_t :2;
    uint8_t enable_shift :1;
    uint8_t enable_shift_park :1;
    CoastDecel coast_decel :1;
    uint8_t :5;
    uint8_t :8;
    uint8_t :8;
    uint8_t :4;
    uint8_t rc :4;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCmdVelocityMps(float velocity_m_s) {
        cmd = std::clamp<float>(std::round(velocity_m_s / 0.0025f), -INT16_MAX, INT16_MAX);
    }
    void setCmdAccelMps(float accel_m_s) {
        cmd = std::clamp<float>(std::round(accel_m_s / 0.0005f), -INT16_MAX, INT16_MAX);
    }
    float cmdVelocityMps() const {
        return std::clamp(cmd * 0.0025f, -7.0f, 45.0f);
    }
    float cmdAccelMps() const {
        return std::clamp(cmd * 0.0005f, -6.0f, 3.0f);
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgUlcCmd));
struct MsgUlcCfg {
    static constexpr uint32_t ID = 0x285;
    static constexpr size_t PERIOD_MS = 200;
    static constexpr size_t TIMEOUT_MS = 1000;
    uint8_t limit_accel;         // 0.025 m/s^2, 0.3 to 3.0 m/s^2
    uint8_t limit_decel;         // 0.025 m/s^2, 0.3 to 6.0 m/s^2
    uint8_t limit_jerk_throttle; // 0.1 m/s^3, 1.0 to 25.5 m/s^3
    uint8_t limit_jerk_brake;    // 0.1 m/s^3, 1.0 to 25.5 m/s^3
    uint8_t :8;
    uint8_t :8;
    uint8_t :4;
    uint8_t rc :4;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    bool operator==(const MsgUlcCfg& _other) const {
        return memcmp(this, &_other, sizeof(*this)) == 0;
    }
    bool operator!=(const MsgUlcCfg& _other) const {
        return !(*this == _other);
    }
    void setLimitAccelMps(float accel_m_s2) {
        if (accel_m_s2 < 0 || std::isinf(accel_m_s2)) {
            limit_accel = UINT8_MAX; // Maximum
        } else if (accel_m_s2 > 0) {
            limit_accel = std::clamp<float>(std::round(accel_m_s2 * 40), 1, UINT8_MAX - 1);
        } else {
            limit_accel = 0; // Default
        }
    }
    void setLimitDecelMps(float decel_m_s2) {
        if (decel_m_s2 < 0 || std::isinf(decel_m_s2)) {
            limit_decel = UINT8_MAX; // Maximum
        } else if (decel_m_s2 > 0) {
            limit_decel = std::clamp<float>(std::round(decel_m_s2 * 40), 1, UINT8_MAX - 1);
        } else {
            limit_decel = 0; // Default
        }
    }
    void setLimitJerkThrottleMps(float jerk_m_s3) {
        if (jerk_m_s3 < 0 || std::isinf(jerk_m_s3)) {
            limit_jerk_throttle = UINT8_MAX; // Maximum
        } else if (jerk_m_s3 > 0) {
            limit_jerk_throttle = std::clamp<float>(std::round(jerk_m_s3 * 10), 1, UINT8_MAX - 1);
        } else {
            limit_jerk_throttle = 0; // Default
        }
    }
    void setLimitJerkBrakeMps(float jerk_m_s3) {
        if (jerk_m_s3 < 0 || std::isinf(jerk_m_s3)) {
            limit_jerk_brake = UINT8_MAX; // Maximum
        } else if (jerk_m_s3 > 0) {
            limit_jerk_brake = std::clamp<float>(std::round(jerk_m_s3 * 10), 1, UINT8_MAX - 1);
        } else {
            limit_jerk_brake = 0; // Default
        }
    }
    float limitAccelMps() const {
        if (limit_accel == 0) {
            return 0; // Default
        } else {
            return std::clamp(limit_accel * 0.025f, 0.3f, 3.0f);
        }
    }
    float limitDecelMps() const {
        if (limit_decel == 0) {
            return 0; // Default
        } else {
            return std::clamp(limit_decel * 0.025f, 0.3f, 6.0f);
        }
    }
    float limitJerkThrottleMps() const {
        if (limit_jerk_throttle == 0) {
            return 0; // Default
        } else {
            return std::clamp(limit_jerk_throttle * 0.1f, 1.0f, 25.0f);
        }
    }
    float limitJerkBrakeMps() const {
        if (limit_jerk_brake == 0) {
            return 0; // Default
        } else {
            return std::clamp(limit_jerk_brake * 0.1f, 1.0f, 25.0f);
        }
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgUlcCfg));
struct MsgUlcReport {
    static constexpr uint32_t ID = 0x280;
    static constexpr size_t PERIOD_MS = 20;
    static constexpr size_t TIMEOUT_MS = 500;
    int16_t vel_ref :13; // 0.02 m/s,
    MsgUlcCmd::CmdType cmd_type :3;
    int16_t vel_meas :13; // 0.02 m/s
    uint8_t override_active :1;
    uint8_t override_latched :1;
    uint8_t preempted :1;
    int8_t accel_ref;  // 0.05 m/s^2
    int8_t accel_meas; // 0.05 m/s^2
    uint8_t ready :1;
    uint8_t enabled :1;
    MsgUlcCmd::CoastDecel coast_decel :1;
    uint8_t timeout :1;
    uint8_t bad_crc :1;
    uint8_t bad_rc :1;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setVelocityRefMps(float velocity_m_s) {
        if (std::isfinite(velocity_m_s)) {
            vel_ref = std::clamp<float>(velocity_m_s * 50, -(INT16_MAX >> 3), INT16_MAX >> 3);
        } else {
            vel_ref = INT16_MIN >> 3;
        }
    }
    bool velocityRefValid() const {
        return vel_ref != INT16_MIN >> 3;
    }
    float velocityRefMps() const {
        if (velocityRefValid()) {
            return vel_ref * 0.02f;
        }
        return NAN;
    }
    void setVelocityMeasMps(float velocity_m_s) {
        if (std::isfinite(velocity_m_s)) {
            vel_meas = std::clamp<float>(velocity_m_s * 50, -(INT16_MAX >> 3), INT16_MAX >> 3);
        } else {
            vel_meas = INT16_MIN >> 3;
        }
    }
    bool velocityMeasValid() const {
        return vel_meas != INT16_MIN >> 3;
    }
    float velocityMeasMps() const {
        if (velocityMeasValid()) {
            return vel_meas * 0.02f;
        }
        return NAN;
    }
    void setAccelRefMps(float accel_m_s2) {
        if (std::isfinite(accel_m_s2)) {
            accel_ref = std::clamp<float>(accel_m_s2 * 20, -INT8_MAX, INT8_MAX);
        } else {
            accel_ref = INT8_MIN;
        }
    }
    bool accelRefValid() const {
        return accel_ref != INT8_MIN;
    }
    float accelRefMps() const {
        if (accelRefValid()) {
            return accel_ref * 0.05f;
        }
        return NAN;
    }
    void setAccelMeasMps(float accel_m_s2) {
        if (std::isfinite(accel_m_s2)) {
            accel_meas = std::clamp<float>(accel_m_s2 * 20, -INT8_MAX, INT8_MAX);
        } else {
            accel_meas = INT8_MIN;
        }
    }
    bool accelMeasValid() const {
        return accel_meas != INT8_MIN;
    }
    int8_t accelMeasMpsx20() const {
        return accel_meas;
    }
    float accelMeasMps() const {
        if (accelMeasValid()) {
            return accel_meas * 0.05f;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgUlcReport));

struct MsgAccel {
    static constexpr uint32_t ID = 0x2A0;
    static constexpr size_t PERIOD_MS = 10;
    static constexpr size_t TIMEOUT_MS = 200;
    int16_t x; // 0.01 m/s^2, forward positive, backward negative
    int16_t y; // 0.01 m/s^2, left positive, right negative
    int16_t z; // 0.01 m/s^2, up positive, down negative
    uint8_t :6;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        x = UNKNOWN;
        y = UNKNOWN;
        z = UNKNOWN;
        rc = save;
    }
    void setAccelXMps2(float m_s2) { setAccelMps2(x, m_s2); }
    void setAccelYMps2(float m_s2) { setAccelMps2(y, m_s2); }
    void setAccelZMps2(float m_s2) { setAccelMps2(z, m_s2); }
    bool accelXValid() const { return accelValid(x); }
    bool accelYValid() const { return accelValid(y); }
    bool accelZValid() const { return accelValid(z); }
    float accelXMps2() const { return accelMps2(x); }
    float accelYMps2() const { return accelMps2(y); }
    float accelZMps2() const { return accelMps2(z); }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
private:
    static constexpr int16_t UNKNOWN = INT16_MIN;
    static constexpr int16_t MAX = INT16_MAX;
    static void setAccelMps2(int16_t &u, float m_s2) {
        if (std::isfinite(m_s2)) {
            u = std::clamp<float>(m_s2 * 100, -MAX, MAX);
        } else {
            u = UNKNOWN;
        }
    }
    static bool accelValid(const int16_t &u) {
        return u != UNKNOWN;
    }
    static float accelMps2(const int16_t &u) {
        if (accelValid(u)) {
            return u * 0.01f;
        }
        return NAN;
    }
};
static_assert(8 == sizeof(MsgAccel));

struct MsgGyro {
    static constexpr uint32_t ID = 0x2A1;
    static constexpr size_t PERIOD_MS = 10;
    static constexpr size_t TIMEOUT_MS = 200;
    int16_t x; // 0.0002 rad/s, roll, right positive, left negative
    int16_t y; // 0.0002 rad/s, pitch, down positive, up negative
    int16_t z; // 0.0002 rad/s, yaw, left positive, right negative
    uint8_t :6;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        x = UNKNOWN;
        y = UNKNOWN;
        z = UNKNOWN;
        rc = save;
    }
    void setGyroXRadS(float rad_s) { setGyroRadS(x, rad_s); }
    void setGyroYRadS(float rad_s) { setGyroRadS(y, rad_s); }
    void setGyroZRadS(float rad_s) { setGyroRadS(z, rad_s); }
    bool gyroXValid() const { return gyroValid(x); }
    bool gyroYValid() const { return gyroValid(y); }
    bool gyroZValid() const { return gyroValid(z); }
    float gyroXRadS() const { return gyroRadS(x); }
    float gyroXDegS() const { return gyroDegS(x); }
    float gyroYRadS() const { return gyroRadS(y); }
    float gyroYDegS() const { return gyroDegS(y); }
    float gyroZRadS() const { return gyroRadS(z); }
    float gyroZDegS() const { return gyroDegS(z); }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
private:
    static constexpr int16_t UNKNOWN = INT16_MIN;
    static constexpr int16_t MAX = INT16_MAX;
    static void setGyroRadS(int16_t &u, float rad_s) {
        if (std::isfinite(rad_s)) {
            u = std::clamp<float>(rad_s * 5000, -MAX, MAX);
        } else {
            u = UNKNOWN;
        }
    }
    static bool gyroValid(const int16_t &u) {
        return u != UNKNOWN;
    }
    static float gyroRadS(const int16_t &u) {
        if (gyroValid(u)) {
            return u * 0.0002f;
        }
        return NAN;
    }
    static float gyroDegS(const int16_t &u) {
        return gyroRadS(u) * (float)(180 / M_PI);
    }
};
static_assert(8 == sizeof(MsgGyro));

struct MsgWheelSpeedRad {
    static constexpr uint32_t ID = 0x2A4;
    static constexpr size_t PERIOD_MS = 10;
    static constexpr size_t TIMEOUT_MS = 100;
    static constexpr int16_t UNKNOWN = INT16_MIN;
    static constexpr int16_t MAX = INT16_MAX;
    int16_t front_left;  // 0.01 rad/s
    int16_t front_right; // 0.01 rad/s
    int16_t rear_left;   // 0.01 rad/s
    int16_t rear_right;  // 0.01 rad/s
    void setFrontLeftRadS(float rad_s) { setSpeedRadS(front_left, rad_s); }
    void setFrontRightRadS(float rad_s) { setSpeedRadS(front_right, rad_s); }
    void setRearLeftRadS(float rad_s) { setSpeedRadS(rear_left, rad_s); }
    void setRearRightRadS(float rad_s) { setSpeedRadS(rear_right, rad_s); }
    bool frontLeftValid() const { return speedValid(front_left); }
    bool frontRightValid() const { return speedValid(front_right); }
    bool rearLeftValid() const { return speedValid(rear_left); }
    bool rearRightValid() const { return speedValid(rear_right); }
    float frontLeftRadS() const { return speedRadS(front_left); }
    float frontLeftDegS() const { return speedDegS(front_left); }
    float frontRightRadS() const { return speedRadS(front_right); }
    float frontRightDegS() const { return speedDegS(front_right); }
    float rearLeftRadS() const { return speedRadS(rear_left); }
    float rearLeftDegS() const { return speedDegS(rear_left); }
    float rearRightRadS() const { return speedRadS(rear_right); }
    float rearRightDegS() const { return speedDegS(rear_right); }
    void reset() {
        front_left = UNKNOWN;
        front_right = UNKNOWN;
        rear_left = UNKNOWN;
        rear_right = UNKNOWN;
    }
private:
    static void setSpeedRadS(int16_t &x, float rad_s) {
        if (std::isfinite(rad_s)) {
            x = std::clamp<float>(rad_s * 100, -MAX, MAX);
        } else {
            x = UNKNOWN;
        }
    }
    static bool speedValid(const int16_t &x) {
        return x != UNKNOWN;
    }
    static float speedRadS(const int16_t &x) {
        if (speedValid(x)) {
            return x * 0.01f;
        }
        return NAN;
    }
    static float speedDegS(const int16_t &x) {
        return speedRadS(x) * (float)(180 / M_PI);
    }
};
static_assert(8 == sizeof(MsgWheelSpeedRad));

struct MsgWheelSpeedKph {
    static constexpr uint32_t ID = 0x2A6;
    static constexpr size_t PERIOD_MS = 10;
    static constexpr size_t TIMEOUT_MS = 100;
    static constexpr int16_t UNKNOWN = INT16_MIN;
    static constexpr int16_t MAX = INT16_MAX;
    int16_t front_left;  // 0.01 kph
    int16_t front_right; // 0.01 kph
    int16_t rear_left;   // 0.01 kph
    int16_t rear_right;  // 0.01 kph
    void setFrontLeftKph(float kph) { setSpeedKph(front_left, kph); }
    void setFrontRightKph(float kph) { setSpeedKph(front_right, kph); }
    void setRearLeftKph(float kph) { setSpeedKph(rear_left, kph); }
    void setRearRightKph(float kph) { setSpeedKph(rear_right, kph); }
    bool frontLeftValid() const { return speedValid(front_left); }
    bool frontRightValid() const { return speedValid(front_right); }
    bool rearLeftValid() const { return speedValid(rear_left); }
    bool rearRightValid() const { return speedValid(rear_right); }
    float frontLeftKph() const { return speedKph(front_left); }
    float frontRightKph() const { return speedKph(front_right); }
    float rearLeftKph() const { return speedKph(rear_left); }
    float rearRightKph() const { return speedKph(rear_right); }
    void reset() {
        front_left = UNKNOWN;
        front_right = UNKNOWN;
        rear_left = UNKNOWN;
        rear_right = UNKNOWN;
    }
private:
    static void setSpeedKph(int16_t &x, float kph) {
        if (std::isfinite(kph)) {
            x = std::clamp<float>(kph * 100, -MAX, MAX);
        } else {
            x = UNKNOWN;
        }
    }
    static bool speedValid(const int16_t &x) {
        return x != UNKNOWN;
    }
    static float speedKph(const int16_t &x) {
        if (speedValid(x)) {
            return x * 0.01f;
        }
        return NAN;
    }
};
static_assert(8 == sizeof(MsgWheelSpeedKph));

struct MsgWheelPosition {
    static constexpr uint32_t ID = 0x2A5;
    static constexpr size_t PERIOD_MS = 20;
    static constexpr size_t TIMEOUT_MS = 250;
    int16_t front_left;
    int16_t front_right;
    int16_t rear_left;
    int16_t rear_right;
    void reset() {
        memset(this, 0x00, sizeof(*this));
    }
};
static_assert(8 == sizeof(MsgWheelPosition));

struct MsgTurnSignalCmd {
    static constexpr uint32_t ID = 0x2C1;
    static constexpr size_t PERIOD_MS = 50;
    static constexpr size_t TIMEOUT_MS = 250;
    TurnSignal cmd :2;
    uint8_t :2;
    uint8_t rc :4;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(2 == sizeof(MsgTurnSignalCmd));
struct MsgTurnSignalReport {
    static constexpr uint32_t ID = 0x2C2;
    static constexpr size_t PERIOD_MIN =  20;
    static constexpr size_t PERIOD_MS  = 100;
    static constexpr size_t PERIOD_MAX = 125;
    static constexpr size_t TIMEOUT_MS = 400;
    TurnSignal input :2;
    TurnSignal cmd :2;
    TurnSignal output :2;
    TurnSignal feedback :2;
    uint8_t fault_comms_vehicle :1;
    uint8_t :7;
    uint8_t degraded_cmd_type :1;
    uint8_t degraded_comms_dbw_steer :1;
    uint8_t degraded_comms_dbw_brake :1;
    uint8_t degraded_comms_dbw_thrtl :1;
    uint8_t degraded_comms_vehicle :1;
    uint8_t degraded_control_performance :1;
    uint8_t :2;
    uint8_t :5;
    uint8_t override_active :1;
    uint8_t override_other :1;
    uint8_t :1;
    uint8_t ready :1;
    uint8_t degraded :1;
    uint8_t fault :1;
    uint8_t timeout :1;
    uint8_t bad_crc :1;
    uint8_t bad_rc :1;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(6 == sizeof(MsgTurnSignalReport));

struct MsgMiscCmd {
    static constexpr uint32_t ID = 0x2C0;
    static constexpr size_t PERIOD_MS = 50;
    static constexpr size_t TIMEOUT_MS = 250;
    enum class PrkBrkCmd : uint8_t {
        None = 0,
        On = 1,
        Off = 2,
    };
    enum class BoolCmd : uint8_t {
        None = 0,
        Off = 1,
        On = 2,
    };
    enum class DoorSelect : uint8_t {
        None = 0,
        Driver = 1,
        Passenger = 2,
        RearLeft = 3,
        RearRight = 4,
        Trunk = 14,
        Hood = 15,
    };
    enum class DoorCmd : uint8_t {
        None = 0,
        Open = 1,
        Close = 2,
    };
    enum class InfraredCmd : uint8_t {
        None = 0,
        Off = 1,
        Marker = 2,
        On = 3,
    };
    TurnSignal turn_signal_cmd :2;
    PrkBrkCmd parking_brake_cmd :2;
    BoolCmd headlight_low_cmd :2;
    BoolCmd headlight_high_cmd :2;
    DoorSelect door_select :4;
    DoorCmd door_cmd :4;
    BoolCmd blackout_cmd :2;
    InfraredCmd infrared_cmd :2;
    uint8_t :4;
    uint8_t crc;
    void reset() {
        memset(this, 0x00, sizeof(*this));
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(4 == sizeof(MsgMiscCmd));
struct MsgMiscReport1 {
    static constexpr uint32_t ID = 0x2C4;
    static constexpr size_t PERIOD_MS = 50;
    static constexpr size_t TIMEOUT_MS = 200;
    TurnSignal turn_signal :2;
    PrkBrkStat parking_brake :2;
    uint8_t pasngr_detect :1;
    uint8_t pasngr_airbag :1;
    uint8_t buckle_driver :1;
    uint8_t buckle_pasngr :1;
    uint8_t door_driver :1;
    uint8_t door_passenger :1;
    uint8_t door_rear_left :1;
    uint8_t door_rear_right :1;
    uint8_t door_hood :1;
    uint8_t door_trunk :1;
    uint8_t :2;
    uint8_t btn_ld_ok :1;
    uint8_t btn_ld_up :1;
    uint8_t btn_ld_down :1;
    uint8_t btn_ld_left :1;
    uint8_t btn_ld_right :1;
    uint8_t :1;
    uint8_t btn_rd_ok :1;
    uint8_t btn_rd_up :1;
    uint8_t btn_rd_down :1;
    uint8_t btn_rd_left :1;
    uint8_t btn_rd_right :1;
    uint8_t :1;
    uint8_t btn_cc_mode :1;
    uint8_t btn_cc_on :1;
    uint8_t btn_cc_off :1;
    uint8_t btn_cc_res :1;
    uint8_t btn_cc_cncl :1;
    uint8_t btn_cc_on_off :1;
    uint8_t btn_cc_res_cncl :1;
    uint8_t btn_cc_res_inc :1;
    uint8_t btn_cc_res_dec :1;
    uint8_t btn_cc_set_inc :1;
    uint8_t btn_cc_set_dec :1;
    uint8_t btn_acc_gap_inc :1;
    uint8_t btn_acc_gap_dec :1;
    uint8_t btn_limit_on_off :1;
    uint8_t btn_la_on_off :1;
    uint8_t btn_apa :1;
    uint8_t btn_media :1;
    uint8_t btn_vol_inc :1;
    uint8_t btn_vol_dec :1;
    uint8_t btn_mute :1;
    uint8_t btn_speak :1;
    uint8_t btn_prev :1;
    uint8_t btn_next :1;
    uint8_t btn_call_start :1;
    uint8_t btn_call_end :1;
    uint8_t :1;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgMiscReport1));
struct MsgMiscReport2 {
    static constexpr uint32_t ID = 0x2C5;
    static constexpr size_t PERIOD_MS = 50;
    static constexpr size_t TIMEOUT_MS = 200;
    enum class HeadlightCtrlLow : uint8_t {
        Unknown = 0,
        Off = 1,
        On = 2,
        Auto = 3,
        Park = 4,
    };
    enum class HeadlightCtrlHigh : uint8_t {
        Unknown = 0,
        Off = 1,
        On = 2,
        Auto = 3,
        Flash = 4,
    };
    enum class WiperFront : uint8_t {
        Unknown = 0,
        Off = 1,
        MovingOff = 2,
        ManualOff = 3,
        ManualOn = 4,
        ManualLow = 5,
        ManualHigh = 6,
        AutoOff = 7,
        AutoLow = 8,
        AutoHigh = 9,
        AutoAdjust = 10,
        MistFlick = 11,
        Wash = 12,
        CourtesyWipe = 13,
        Stalled = 14,
    };
    enum class AmbientLight : uint8_t {
        Unknown = 0,
        Dark = 1,
        Medium = 2,
        Light = 3,
    };
    enum class Blackout : uint8_t {
        Unknown = 0,
        Off = 1,
        On = 2,
    };
    HeadlightCtrlLow headlight_low_control :3;
    uint8_t headlight_low :1;
    HeadlightCtrlHigh headlight_high_control :3;
    uint8_t headlight_high :1;
    WiperFront wiper_front :4;
    uint8_t /*wiper_rear*/ :2;
    AmbientLight ambient_light :2;
    uint8_t lock_driver :1;
    uint8_t lock_passenger :1;
    uint8_t lock_rear_left :1;
    uint8_t lock_rear_right :1;
    Blackout blackout :2;
    uint8_t /*IR*/ :2;
    uint8_t :8;
    uint8_t :8;
    uint8_t outside_air_temp; // -40 to 87 deg C
    uint8_t buckle_row2_driver :1;
    uint8_t buckle_row2_middle :1;
    uint8_t buckle_row2_pasngr :1;
    uint8_t buckle_row3_driver :1;
    uint8_t buckle_row3_middle :1;
    uint8_t buckle_row3_pasngr :1;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        outside_air_temp = UINT8_MAX;
        rc = save;
    }
    void setOutsideAirTempDegC(float deg_c) {
        if (std::isfinite(deg_c)) {
            outside_air_temp = std::clamp<float>((deg_c + 40) * 2, 0, UINT8_MAX - 1);
        } else {
            outside_air_temp = UINT8_MAX;
        }
    }
    bool outsideAirTempValid() const {
        return outside_air_temp != UINT8_MAX;
    }
    float outsideAirTempDegC() const {
        if (outsideAirTempValid()) {
            return (outside_air_temp * 0.5f) - 40;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgMiscReport2));
struct MsgMiscReport3 {
    static constexpr uint32_t ID = 0x2E0;
    static constexpr size_t PERIOD_MS = 500;
    static constexpr size_t TIMEOUT_MS = 2500;
    uint8_t engine_coolant_temp;      // -40 to 214 deg C
    uint8_t engine_oil_temp;          // -40 to 214 deg C
    uint8_t trans_oil_temp;           // -40 to 214 deg C
    uint8_t trans_clutch_temp;        // -40 to 214 deg C
    uint8_t traction_motor_coil_temp; // -40 to 214 deg C
    uint8_t traction_motor_elec_temp; // -40 to 214 deg C
    uint8_t engine_coolant_hot_warn :1;
    uint8_t engine_oil_hot_warn :1;
    uint8_t trans_oil_hot_warn :1;
    uint8_t trans_clutch_hot_warn :1;
    uint8_t traction_motor_coil_hot_warn :1;
    uint8_t traction_motor_elec_hot_warn :1;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        engine_coolant_temp = UINT8_MAX;
        engine_oil_temp = UINT8_MAX;
        trans_oil_temp = UINT8_MAX;
        trans_clutch_temp = UINT8_MAX;
        traction_motor_coil_temp = UINT8_MAX;
        traction_motor_elec_temp = UINT8_MAX;
        rc = save;
    }
    void setEngineCoolantTempDegC(float deg_c) { setTempDegC(engine_coolant_temp, deg_c); }
    void setEngineOilTempDegC(float deg_c) { setTempDegC(engine_oil_temp, deg_c); }
    void setTransOilTempDegC(float deg_c) { setTempDegC(trans_oil_temp, deg_c); }
    void setTransClutchTempDegC(float deg_c) { setTempDegC(trans_clutch_temp, deg_c); }
    void setTractionMotorCoilTempDegC(float deg_c) { setTempDegC(traction_motor_coil_temp, deg_c); }
    void setTractionMotorElecTempDegC(float deg_c) { setTempDegC(traction_motor_elec_temp, deg_c); }
    bool engineCoolantTempValid() const { return tempValid(engine_coolant_temp); }
    bool engineOilTempValid() const { return tempValid(engine_oil_temp); }
    bool transOilTempValid() const { return tempValid(trans_oil_temp); }
    bool transClutchTempValid() const { return tempValid(trans_clutch_temp); }
    bool tractionMotorTempCoilValid() const { return tempValid(traction_motor_coil_temp); }
    bool tractionMotorTempElecValid() const { return tempValid(traction_motor_elec_temp); }
    float engineCoolantTempDegC() const { return tempDegC(engine_coolant_temp); }
    float engineOilTempDegC() const { return tempDegC(engine_oil_temp); }
    float transOilTempDegC() const { return tempDegC(trans_oil_temp); }
    float transClutchTempDegC() const { return tempDegC(trans_clutch_temp); }
    float tractionMotorCoilTempDegC() const { return tempDegC(traction_motor_coil_temp); }
    float tractionMotorElecTempDegC() const { return tempDegC(traction_motor_elec_temp); }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
private:
    static void setTempDegC(uint8_t &u, float deg_c) {
        if (std::isfinite(deg_c)) {
            u = std::clamp<float>(std::round(deg_c + 40), 0, UINT8_MAX - 1);
        } else {
            u = UINT8_MAX;
        }
    }
    static bool tempValid(const uint8_t &u) {
        return u != UINT8_MAX;
    }
    static float tempDegC(const uint8_t &u) {
        if (tempValid(u)) {
            return u - 40;
        }
        return NAN;
    }
};
static_assert(8 == sizeof(MsgMiscReport3));

struct MsgDriveModeCmd {
    static constexpr uint32_t ID = 0x2C6;
    static constexpr size_t PERIOD_MS = 50;
    static constexpr size_t TIMEOUT_MS = 250;
    DriveMode drive_mode_cmd : 4;
    DriveMode suspension_mode_cmd :4;
    AwdMode awd_mode_cmd :3;
    uint8_t :1;
    DiffLock rear_diff_cmd :2;
    DiffLock front_diff_cmd :2;
    OnePedalMode one_pedal_cmd :2;
    uint8_t :6;
    uint8_t crc;
    void reset() {
        memset(this, 0x00, sizeof(*this));
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(4 == sizeof(MsgDriveModeCmd));
struct MsgDriveModeReport1 {
    static constexpr uint32_t ID = 0x2C7;
    static constexpr size_t PERIOD_MIN =  20;
    static constexpr size_t PERIOD_MS  = 100;
    static constexpr size_t PERIOD_MAX = 125;
    static constexpr size_t TIMEOUT_MS = 400;
    DriveMode drive_mode :4;
    DriveMode drive_mode_cmd :4;
    DriveMode suspension_mode :4;
    DriveMode suspension_mode_cmd :4;
    AwdMode awd_mode :3;
    uint8_t :1;
    AwdMode awd_mode_cmd :3;
    uint8_t :1;
    DiffLock rear_diff :2;
    DiffLock rear_diff_cmd :2;
    DiffLock front_diff :2;
    DiffLock front_diff_cmd :2;
    uint8_t :2; // suspension_firm
    uint8_t :2; // suspension_firm_cmd
    OnePedalMode one_pedal :2;
    OnePedalMode one_pedal_cmd :2;
    uint8_t :5;
    uint8_t override_active :1;
    uint8_t override_other :1;
    uint8_t :1; // override_latched
    uint8_t ready :1;
    uint8_t :1; // enabled
    uint8_t fault :1;
    uint8_t :1; // timeout
    uint8_t bad_crc :1;
    uint8_t :1; // bad_rc
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgDriveModeReport1));
struct MsgDriveModeReport2 {
    static constexpr uint32_t ID = 0x30C;
    static constexpr size_t PERIOD_MS  = 200;
    static constexpr size_t TIMEOUT_MS = 1000;
    uint8_t degraded :1;
    uint8_t degraded_cmd_type :1;
    uint8_t degraded_comms_dbw_steer :1;
    uint8_t degraded_comms_dbw_brake :1;
    uint8_t degraded_comms_dbw_thrtl :1;
    uint8_t degraded_comms_vehicle :1;
    uint8_t degraded_control_performance :1;
    uint8_t :1;
    uint8_t :3;
    uint8_t fault_comms_vehicle :1;
    uint8_t :4;
    uint8_t :8;
    uint8_t :8;
    uint8_t :8;
    uint8_t :8;
    uint8_t support_drive_mode_cmd :1;
    uint8_t support_suspension_mode_cmd :1;
    uint8_t support_awd_mode_cmd :1;
    uint8_t support_rear_diff_cmd :1;
    uint8_t support_front_diff_cmd :1;
    uint8_t support_one_pedal_cmd :1;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgDriveModeReport2));

struct MsgGpioCmd {
    static constexpr size_t TIMEOUT_MS = 200;
    enum class GpioCmd : uint8_t {
        Passive = 0,
        Low = 1,
    };
    enum class SsrCmd : uint8_t {
        Passive = 0,
        Active = 1,
    };
    GpioCmd gpio1_cmd :1;
    GpioCmd gpio2_cmd :1;
    GpioCmd gpio3_cmd :1;
    GpioCmd gpio4_cmd :1;
    GpioCmd gpio5_cmd :1;
    GpioCmd gpio6_cmd :1;
    SsrCmd ssr1_cmd :1;
    SsrCmd ssr2_cmd :1;
    uint8_t :4;
    uint8_t rc :4;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(3 == sizeof(MsgGpioCmd));
struct MsgGpioReport {
    static constexpr size_t PERIOD_MIN = 10;
    static constexpr size_t PERIOD_MAX = 100;
    static constexpr size_t TIMEOUT_MS = 250;
    using GpioCmd = MsgGpioCmd::GpioCmd;
    using SsrCmd = MsgGpioCmd::SsrCmd;
    enum class GpioStatus : uint8_t {
        Low = 0,
        High = 1,
    };
    GpioCmd gpio1_cmd :1;
    GpioCmd gpio2_cmd :1;
    GpioCmd gpio3_cmd :1;
    GpioCmd gpio4_cmd :1;
    GpioCmd gpio5_cmd :1;
    GpioCmd gpio6_cmd :1;
    SsrCmd ssr1_cmd :1;
    SsrCmd ssr2_cmd :1;
    GpioStatus gpio1_status :1;
    GpioStatus gpio2_status :1;
    GpioStatus gpio3_status :1;
    GpioStatus gpio4_status :1;
    GpioStatus gpio5_status :1;
    GpioStatus gpio6_status :1;
    uint8_t :2;
    uint8_t :8;
    uint8_t gpio1_cmd_supported :1;
    uint8_t gpio2_cmd_supported :1;
    uint8_t gpio3_cmd_supported :1;
    uint8_t gpio4_cmd_supported :1;
    uint8_t gpio5_cmd_supported :1;
    uint8_t gpio6_cmd_supported :1;
    uint8_t ssr1_cmd_supported :1;
    uint8_t ssr2_cmd_supported :1;
    uint8_t :3;
    uint8_t timeout :1;
    uint8_t bad_crc :1; // Invalid CRC in MsgGpioCmd
    uint8_t bad_rc :1; // Invalid rolling counter in MsgGpioCmd
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void reset(const MsgGpioReport& previous) {
        memset(this, 0x00, sizeof(*this));
        rc = previous.rc;
    }
    bool needsUpdate(const MsgGpioReport& previous) const {
        // Check for changes and ignore CRC
        return memcmp(this, &previous, offsetof(typeof(*this), crc)) != 0;
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(6 == sizeof(MsgGpioReport));
struct MsgGpioGatewayCmd : public MsgGpioCmd {
    static constexpr uint32_t ID = 0x2D0;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
struct MsgGpioGatewayReport : public MsgGpioReport {
    static constexpr uint32_t ID = 0x2D1;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
struct MsgGpioShiftCmd : public MsgGpioCmd {
    static constexpr uint32_t ID = 0x2D2;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
struct MsgGpioShiftReport : public MsgGpioReport {
    static constexpr uint32_t ID = 0x2D3;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
struct MsgGpioMiscCmd : public MsgGpioCmd {
    static constexpr uint32_t ID = 0x2D4;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
struct MsgGpioMiscReport : public MsgGpioReport {
    static constexpr uint32_t ID = 0x2D5;
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};

struct MsgRemoteReport {
    static constexpr uint32_t ID = 0x2D8;
    static constexpr size_t PERIOD_MIN = 10;
    static constexpr size_t PERIOD_MS  = 100;
    static constexpr size_t PERIOD_MAX = 100;
    static constexpr size_t TIMEOUT_MS = 250;
    enum class Mode : uint8_t {
        Interject = 0,
        Arbitrate = 1,
        Disabled = 15,
    };
    enum class State : uint8_t {
        EStop         = 0,  // Remote e-stop (press/timeout/fault)
        RemotePause   = 1,  // Remote pause
        RemoteControl = 2,  // Remote control active
        LocalControl  = 3,  // DBW control allowed
        CanTimeout    = 15, // Lost CAN comms to receiver
    };
    static constexpr const char * modeToString(Mode x) {
        switch (x) {
            case Mode::Interject: return "Interject";
            case Mode::Arbitrate: return "Arbitrate";
            case Mode::Disabled:  return "Disabled";
        }
        return "Unknown";
    }
    Mode remote_control_mode :4; // Parameter RemoteControlMode value
    State remote_control_state :4;
    int8_t rssi_dbm; // 1 dBm
    uint8_t battery_pc :7; // 1 %
    uint8_t battery_charging :1;
    uint8_t :8;
    uint8_t :8;
    uint8_t :8;
    uint8_t estop :1;
    uint8_t estop_press :1;
    uint8_t estop_timeout :1;
    uint8_t estop_fault :1;
    uint8_t timeout_can_joy :1;
    uint8_t timeout_can_sys :1;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rssi_dbm = INT8_MIN;
        battery_pc = UINT8_MAX >> 1;
        rc = save;
    }
    void reset(const MsgRemoteReport& previous) {
        memset(this, 0x00, sizeof(*this));
        rc = previous.rc;
    }
    bool needsUpdate(const MsgRemoteReport& previous) const {
        // Check for changes and ignore CRC
        return memcmp(this, &previous, offsetof(typeof(*this), crc)) != 0;
    }
    void setRssiDbm(float dbm) {
        if (std::isfinite(dbm)) {
            rssi_dbm = std::clamp<float>(dbm, -INT8_MAX, INT8_MAX);
        } else {
            rssi_dbm = INT8_MIN;
        }
    }
    float rssiDbm() const {
        if (rssi_dbm != INT8_MIN) {
            return rssi_dbm;
        }
        return NAN;
    }
    void setBatteryPc(float percent) {
        if (std::isfinite(percent)) {
            battery_pc = std::clamp<float>(percent, 0, 100);
        } else {
            battery_pc = UINT8_MAX >> 1;
        }
    }
    float batteryPc() const {
        if (battery_pc != UINT8_MAX >> 1) {
            return battery_pc;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgRemoteReport));

struct MsgRemoteReportLegacy {
    static constexpr uint32_t ID = MsgRemoteReport::ID;
    static constexpr size_t PERIOD_MIN = MsgRemoteReport::PERIOD_MIN;
    static constexpr size_t PERIOD_MS  = MsgRemoteReport::PERIOD_MS;
    static constexpr size_t PERIOD_MAX = MsgRemoteReport::PERIOD_MAX;
    static constexpr size_t TIMEOUT_MS = MsgRemoteReport::TIMEOUT_MS;
    using Mode = MsgRemoteReport::Mode;
    using State = MsgRemoteReport::State;
    static constexpr const char * modeToString(Mode x) {
        return MsgRemoteReport::modeToString(x);
    }
    Mode remote_control_mode :4; // Parameter RemoteControlMode value
    State remote_control_state :4;
    uint8_t :8;
    uint8_t :3;
    uint8_t timeout :1;
    uint8_t :2;
    uint8_t rc :2;
    uint8_t crc;
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(4 == sizeof(MsgRemoteReportLegacy));

struct MsgDriverAssist {
    static constexpr uint32_t ID = 0x2C8;
    static constexpr size_t PERIOD_MIN =  10;
    static constexpr size_t PERIOD_MAX = 100;
    static constexpr size_t TIMEOUT_MS = 350;
    enum class DecelSrc : uint8_t {
        None = 0,
        AEB = 1, // Automated Emergency Braking
        ACC = 2, // Adaptive Cruise Control
        RBA = 3, // Reverse Brake Assist
        CTA = 4, // Cross Traffic Alert
    };
    uint8_t decel; // 0.05 m/s^2
    DecelSrc decel_src :3;
    uint8_t fcw_active :1;    // Forward Collision Warning
    uint8_t fcw_enabled :1;   // Forward Collision Warning
    uint8_t :3;
    uint8_t aeb_active :1;    // Automated Emergency Braking
    uint8_t aeb_precharge :1; // Automated Emergency Braking
    uint8_t aeb_enabled :1;   // Automated Emergency Braking
    uint8_t acc_braking :1;   // Adaptive Cruise Control
    uint8_t acc_enabled :1;   // Adaptive Cruise Control
    uint8_t :3;
    uint8_t blis_l_alert :1;   // Blind Spot Information System
    uint8_t blis_l_enabled :1; // Blind Spot Information System
    uint8_t blis_r_alert :1;   // Blind Spot Information System
    uint8_t blis_r_enabled :1; // Blind Spot Information System
    uint8_t cta_l_alert :1;    // Cross Traffic Alert
    uint8_t cta_l_enabled :1;  // Cross Traffic Alert
    uint8_t cta_r_alert :1;    // Cross Traffic Alert
    uint8_t cta_r_enabled :1;  // Cross Traffic Alert
    uint8_t cta_l_brake :1;    // Cross Traffic Alert
    uint8_t cta_r_brake :1;    // Cross Traffic Alert
    uint8_t rba_enabled :1;    // Reverse Brake Assist
    uint8_t rba_active :1;     // Reverse Brake Assist
    uint8_t hold_enabled :1;   // Auto Brake Hold
    uint8_t hold_active :1;    // Auto Brake Hold
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    void reset(const MsgDriverAssist& previous) {
        memset(this, 0x00, sizeof(*this));
        rc = previous.rc;
    }
    void setDecelMps2(float m_s2, DecelSrc src) {
        if (src != DecelSrc::None && std::isfinite(m_s2)) {
            decel = std::clamp<float>(std::round(m_s2 / 0.05f), 0u, UINT8_MAX);
            decel_src = src;
        } else {
            decel = 0;
            decel_src = DecelSrc::None;
        }
    }
    float decelMps2() const {
        if (decel_src != DecelSrc::None) {
            return decel * 0.05f;
        }
        return NAN;
    }
    bool needsUpdate(const MsgDriverAssist& previous) const {
        // Check for changes and ignore CRC
        return memcmp(this, &previous, offsetof(typeof(*this), crc)) != 0;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(6 == sizeof(MsgDriverAssist));

struct MsgBattery {
    static constexpr uint32_t ID = 0x2C9;
    static constexpr size_t PERIOD_MS = 100;
    static constexpr size_t TIMEOUT_MS = 350;
    enum class Ignition : uint8_t {
        Unknown = 0,
        Off = 1,
        Accessory = 2,
        Run = 3,
        Start = 4,
    };
    uint16_t soc :10; // 0.1 %
    Ignition ignition :3;
    uint16_t voltage :11; // 0.02 V
    int16_t current :14; // 0.0625 A
    uint16_t :2;
    uint8_t temperature; // degC
    uint8_t :6;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        soc = UINT16_MAX >> 6;
        ignition = Ignition::Unknown;
        voltage = UINT16_MAX >> 5;
        current = INT16_MIN >> 2;
        temperature = UINT8_MAX;
        rc = save;
    }
    void setSocPercent(float pc) {
        if (std::isfinite(pc)) {
            soc = std::clamp<float>(pc / 0.1f, 0, (UINT16_MAX >> 6) - 1);
        } else {
            soc = UINT16_MAX >> 6;
        }
    }
    bool socValid() const {
        return soc != UINT16_MAX >> 6;
    }
    float socPercent() const {
        if (socValid()) {
            return soc * 0.1f;
        }
        return NAN;
    }
    void setVoltageVolts(float volts) {
        if (std::isfinite(volts)) {
            voltage = std::clamp<float>(volts / 0.02f, 0, (UINT16_MAX >> 5) - 1);
        } else {
            voltage = UINT16_MAX >> 5;
        }
    }
    bool voltageValid() const {
        return voltage != UINT16_MAX >> 5;
    }
    float voltageVolts() const {
        if (voltageValid()) {
            return voltage * 0.02f;
        }
        return NAN;
    }
    void setCurrentAmps(float amps) {
        if (std::isfinite(amps)) {
            current = std::clamp<float>(amps / 0.0625f, -(INT16_MAX >> 2), INT16_MAX >> 2);
        } else {
            current = INT16_MIN >> 2;
        }
    }
    bool currentValid() const {
        return current != INT16_MIN >> 2;
    }
    float currentAmps() const {
        if (currentValid()) {
            return current * 0.0625f;
        }
        return NAN;
    }
    void setTemperatureDegC(float deg_c) {
        if (std::isfinite(deg_c)) {
            temperature = std::clamp<float>(deg_c + 40, 0, UINT8_MAX - 1);
        } else {
            temperature = UINT8_MAX;
        }
    }
    bool temperatureValid() const {
        return temperature != UINT8_MAX;
    }
    float temperatureDegC() const {
        if (temperatureValid()) {
            return temperature - 40;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgBattery));

struct MsgBatteryTraction {
    static constexpr uint32_t ID = 0x2CA;
    static constexpr size_t PERIOD_MS = 100;
    static constexpr size_t TIMEOUT_MS = 350;
    enum class ChargeStatus : uint8_t {
        Unknown = 0,
        NotCharging = 1,
        Charging = 2,
        Complete = 3,
        Fault = 7,
    };
    uint16_t soc :10; // 0.1 %
    ChargeStatus status :3;
    uint16_t voltage :11; // 0.5 V
    int16_t current :14; // 0.1 A
    uint8_t :2;
    uint8_t temperature; // degC
    uint8_t :6;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        soc = UINT16_MAX >> 6;
        voltage = UINT16_MAX >> 5;
        current = INT16_MIN >> 2;
        temperature = UINT8_MAX;
        rc = save;
    }
    void setSocPercent(float pc) {
        if (std::isfinite(pc)) {
            soc = std::clamp<float>(pc / 0.1f, 0, (UINT16_MAX >> 6) - 1);
        } else {
            soc = UINT16_MAX >> 6;
        }
    }
    bool socValid() const {
        return soc != UINT16_MAX >> 6;
    }
    float socPercent() const {
        if (socValid()) {
            return soc * 0.1f;
        }
        return NAN;
    }
    void setVoltageVolts(float volts) {
        if (std::isfinite(volts)) {
            voltage = std::clamp<float>(volts / 0.5f, 0, (UINT16_MAX >> 5) - 1);
        } else {
            voltage = UINT16_MAX >> 5;
        }
    }
    bool voltageValid() const {
        return voltage != UINT16_MAX >> 5;
    }
    float voltageVolts() const {
        if (voltageValid()) {
            return voltage * 0.5f;
        }
        return NAN;
    }
    void setCurrentAmps(float amps) {
        if (std::isfinite(amps)) {
            current = std::clamp<float>(amps / 0.1f, -(INT16_MAX >> 2), INT16_MAX >> 2);
        } else {
            current = INT16_MIN >> 2;
        }
    }
    bool currentValid() const {
        return current != INT16_MIN >> 2;
    }
    float currentAmps() const {
        if (currentValid()) {
            return current * 0.1f;
        }
        return NAN;
    }
    void setTemperatureDegC(float deg_c) {
        if (std::isfinite(deg_c)) {
            temperature = std::clamp<float>(deg_c + 40, 0, UINT8_MAX - 1);
        } else {
            temperature = UINT8_MAX;
        }
    }
    bool temperatureValid() const {
        return temperature != UINT8_MAX;
    }
    float temperatureDegC() const {
        if (temperatureValid()) {
            return temperature - 40;
        }
        return NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgBatteryTraction));

struct MsgEyeTracker {
    static constexpr uint32_t ID = 0x2CB;
    static constexpr size_t PERIOD_MS = 200;
    static constexpr size_t TIMEOUT_MS = 500;
    enum class Gaze : uint8_t {
        Other               = 0x0,
        PassengerWindshield = 0x1,
        DriverWindshield    = 0x2,
        InstrumentPanel     = 0x3,
        MediaTablet         = 0x4,
        RearMirror          = 0x6,
        DriverMirror        = 0x8,
        PassengerMirror     = 0x9,
        BelowDashboard      = 0xA,
    };
    uint8_t attention_pc; // 0.4 %
    Gaze gaze :4;
    uint8_t :3;
    uint8_t eyes_present :1;
    uint8_t :6;
    uint8_t rc :2;
    uint8_t crc;
    void setAttentionPercent(float pc) {
        if (std::isfinite(pc)) {
            attention_pc = std::clamp<float>(pc / 0.4f, 0, UINT8_MAX - 1);
        } else {
            attention_pc = UINT8_MAX;
        }
    }
    bool attentionValid() const {
        return attention_pc != UINT8_MAX;
    }
    float attentionPercent() const {
        if (attentionValid()) {
            return attention_pc * 0.4f;
        } else {
            return NAN;
        }
    }
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        attention_pc = UINT8_MAX;
        rc = save;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(4 == sizeof(MsgEyeTracker));

struct MsgSteerFordLmc2 {
    enum class Ramp : uint8_t {
        Slow = 0,
        Medium = 1,
        Fast = 2,
        Immediate = 3,
    };
    enum class Precision : uint8_t {
        Comfortable = 0,
        Precise = 1,
    };
    enum class Control : uint8_t {
        None = 0,
        PathFollowLimited = 1,
        PathFollowExtended = 2,
        SafeRampOut = 3,
    };
    Ramp ramp_request :2;
    Precision precision_request :2;
    Control control_request :3;
    uint8_t hands_off_cnfm_request :1;
    uint8_t :8;
    uint8_t curvature_hi :8;
    uint8_t path_angle_hi :5;
    uint8_t curvature_lo :3;
    uint8_t path_offset_hi :2;
    uint8_t path_angle_lo :6;
    uint8_t path_offset_lo :8;
    uint8_t curve_rate_hi :8;
    uint8_t :5;
    uint8_t curve_rate_lo :3;
    int16_t curvaturex1e5() const {
        uint16_t raw = (curvature_hi << 3)
                     + (curvature_lo << 0);
        return (raw - 1000) * 2;
    }
    float curvature() const {
        uint16_t raw = (curvature_hi << 3)
                     + (curvature_lo << 0);
        return (raw * 2e-5f) - 0.02f;
    }
    int16_t pathAngleRadx1e4() const {
        uint16_t raw = (path_angle_hi << 6)
                     + (path_angle_lo << 0);
        return (raw - 1000) * 5;
    }
    float pathAngleRad() const {
        uint16_t raw = (path_angle_hi << 6)
                     + (path_angle_lo << 0);
        return (raw * 5e-4f) - 0.5f;
    }
    int16_t pathOffsetMx100() const {
        uint16_t raw = (path_offset_hi << 8)
                     + (path_offset_lo << 0);
        return raw - 512;
    }
    float pathOffsetM() const {
        uint16_t raw = (path_offset_hi << 8)
                     + (path_offset_lo << 0);
        return (raw * 0.01f) - 5.12f;
    }
    int16_t curvatureRateM2x1e6() const {
        uint16_t raw = (curve_rate_hi << 3)
                     + (curve_rate_lo << 0);
        return raw - 1024;
    }
    float curvatureRateM2() const {
        uint16_t raw = (curve_rate_hi << 3)
                     + (curve_rate_lo << 0);
        return (raw * 1e-6f) - 0.001024f;
    }
    void setCurvaturex1e5(int16_t curv) {
        uint16_t raw = std::clamp<int16_t>((curv / 2) + 1000, 0, 0x7FF);
        curvature_hi = raw >> 3;
        curvature_lo = raw >> 0;
    }
    void setCurvature(float curv) {
        uint16_t raw = std::clamp<int16_t>((curv + 0.02f) / 2e-5f, 0, 0x7FF);
        curvature_hi = raw >> 3;
        curvature_lo = raw >> 0;
    }
    void setPathAngleRadx1e4(int16_t rad) {
        uint16_t raw = std::clamp<int16_t>((rad / 5) + 1000, 0, 0x7FF);
        path_angle_hi = raw >> 6;
        path_angle_lo = raw >> 0;
    }
    void setPathAngleRad(float rad) {
        uint16_t raw = std::clamp<int16_t>((rad + 0.5f) / 5e-4f, 0, 0x7FF);
        path_angle_hi = raw >> 6;
        path_angle_lo = raw >> 0;
    }
    void setPathOffsetMx100(int16_t m) {
        uint16_t raw = std::clamp<int16_t>(m + 512, 0, 0x3FF);
        path_offset_hi = raw >> 8;
        path_offset_lo = raw >> 0;
    }
    void setPathOffsetM(float m) {
        uint16_t raw = std::clamp<int16_t>((m + 5.12f) / 0.01f, 0, 0x3FF);
        path_offset_hi = raw >> 8;
        path_offset_lo = raw >> 0;
    }
    void setCurvatureRateM2x1e6(int16_t curv) {
        uint16_t raw = std::clamp<int16_t>(curv + 1024, 0, 0x7FF);
        curve_rate_hi = raw >> 3;
        curve_rate_lo = raw >> 0;
    }
    void setCurvatureRateM2(float curv) {
        uint16_t raw = std::clamp<int16_t>((curv + 0.001024f) / 1e-6f, 0, 0x7FF);
        curve_rate_hi = raw >> 3;
        curve_rate_lo = raw >> 0;
    }
};
static_assert(8 == sizeof(MsgSteerFordLmc2));
struct MsgSteerFordLmc2Cmd : public MsgSteerFordLmc2 {
    static constexpr uint32_t ID = 0x2F0;
    static constexpr size_t PERIOD_MS = 50;
    static constexpr size_t TIMEOUT_MS = 350;
};
static_assert(8 == sizeof(MsgSteerFordLmc2Cmd));
struct MsgSteerFordLmc2Oem : public MsgSteerFordLmc2 {
    static constexpr uint32_t ID = 0x2F2;
    static constexpr size_t PERIOD_MS = 50;
    static constexpr size_t TIMEOUT_MS = 250;
};
static_assert(8 == sizeof(MsgSteerFordLmc2Oem));

struct MsgSteerFordLad1 {
    enum class LdwIntensity : uint8_t {
        None = 0,
        Low = 1,
        Medium = 2,
        High = 3,
    };
    enum class LdwStat : uint8_t {
        None = 0,
        Demo = 1,
        WarnLeft = 2,
        SuppressLeft = 3,
        WarnRight = 4,
        SuppressRight = 5,
        SuppressBoth = 7,
    };
    enum class LkaStat : uint8_t {
        None = 0,
        LeftIncremental = 1,
        LeftStandard = 2,
        LeftSuppress = 3,
        RightStandard = 4,
        RightSuppress = 5,
        RightIncremental = 6,
    };
    enum class Ramp : uint8_t {
        Smooth = 0,
        Quick = 1,
    };
    LdwIntensity ldw_intensity :2;
    LdwStat ldw_status :3;
    LkaStat lka_status :3;
    uint8_t curvature_hi :8;
    uint8_t ref_angle_hi :4;
    uint8_t curvature_lo :4;
    uint8_t ref_angle_lo :8;
    uint8_t :7;
    Ramp lka_ramp :1;
    uint8_t :8;
    uint8_t :8;
    uint8_t :8;
    void setCurvature(float curv) {
        uint16_t raw = 0xFFF;
        if (std::isfinite(curv)) {
            raw = std::clamp<float>((curv + 0.01024f) / 5e-6f, 0, 0xFFE);
        }
        curvature_hi = raw >> 4;
        curvature_lo = raw >> 0;
    }
    float curvature() const {
        uint16_t raw = (curvature_hi << 4)
                     + (curvature_lo << 0);
        return raw < 0xFFFu ? (raw * 5e-6f) - 0.01024f : NAN;
    }
    void setRefAngleMRad(float mrad) {
        uint16_t raw = 0xFFF;
        if (std::isfinite(mrad)) {
            raw = std::clamp<float>((mrad + 102.4f) / 0.05f, 0, 0xFFE);
        }
        ref_angle_hi = raw >> 8;
        ref_angle_lo = raw >> 0;
    }
    float refAngleMRad() const {
        uint16_t raw = (ref_angle_hi << 8)
                     + (ref_angle_lo << 0);
        return raw < 0xFFFu ? (raw * 0.05f) - 102.4f : NAN;
    }
};
static_assert(8 == sizeof(MsgSteerFordLad1));
struct MsgSteerFordLad1Cmd : public MsgSteerFordLad1 {
    static constexpr uint32_t ID = 0x2F1;
    static constexpr size_t PERIOD_MS = 30;
    static constexpr size_t TIMEOUT_MS = 350;
};
static_assert(8 == sizeof(MsgSteerFordLad1Cmd));
struct MsgSteerFordLad1Oem : public MsgSteerFordLad1 {
    static constexpr uint32_t ID = 0x2F3;
    static constexpr size_t PERIOD_MS = 30;
    static constexpr size_t TIMEOUT_MS = 200;
};
static_assert(8 == sizeof(MsgSteerFordLad1Oem));

struct MsgSteerFordLad3 {
    static constexpr uint32_t ID = 0x2F4;
    static constexpr size_t PERIOD_MS = 30;
    static constexpr size_t TIMEOUT_MS = 200;
    enum class Confidence : uint8_t {
        Low = 0,
        High = 1,
    };
    enum class Control : uint8_t {
        Unavailable = 0,
        Available = 1,
        InProgress = 2,
        RampOut = 3,
        Denied = 4,
    };
    enum class Limit : uint8_t {
        NotReached = 0,
        Close = 1,
        Reached = 2,
        WithDriverActive = 3,
    };
    enum class Capability : uint8_t {
        None = 0,
        Limited = 1,
        Extended = 2,
        Faulty = 3,
    };
    uint8_t :3;
    Confidence hands_on_confidence :1;
    uint8_t ldw_available :1; // Lane Departure Warning
    uint8_t lka_available :1; // Lane Keep Assist / Lane Centering Assist
    uint8_t deny :1;
    uint8_t hands_off :1;
    uint8_t :8;
    Control control_status :3;
    uint8_t :5;
    uint8_t :8;
    Limit control_limit_status :2;
    uint8_t :4;
    Capability control_capability_status :2;
    uint8_t :8;
    uint8_t :8;
    uint8_t :8;
    void reset() {
        memset(this, 0x00, sizeof(*this));
    }
};
static_assert(8 == sizeof(MsgSteerFordLad3));

struct MsgReserved1 {
    static constexpr uint32_t ID = 0x360;
    static constexpr size_t TIMEOUT_MS = 500;
    uint8_t reserved[8];
};
static_assert(8 == sizeof(MsgReserved1));
struct MsgReserved2 {
    static constexpr uint32_t ID = 0x361;
    static constexpr size_t TIMEOUT_MS = 5000;
    uint8_t reserved[8];
};
static_assert(8 == sizeof(MsgReserved2));
struct MsgReserved3 {
    static constexpr uint32_t ID = 0x362;
    static constexpr size_t TIMEOUT_MS = 2500;
    uint8_t reserved[8];
};
static_assert(8 == sizeof(MsgReserved3));
struct MsgReservedDebug {
    static constexpr uint32_t ID = 0x36F;
    static constexpr size_t TIMEOUT_MS = 1000;
    int16_t nom;
    int16_t min;
    int16_t max;
    uint16_t ms :15;
    uint16_t fault :1;
};
static_assert(8 == sizeof(MsgReservedDebug));

struct MsgTirePressure {
    static constexpr uint32_t ID = 0x380;
    static constexpr size_t PERIOD_MS = 500;
    static constexpr size_t TIMEOUT_MS = 2500;
    static constexpr uint16_t UNKNOWN = UINT16_MAX >> 4;
    static constexpr uint16_t MAX = UNKNOWN - 1;
    uint16_t front_left  :12; // kPa
    uint16_t front_right :12; // kPa
    uint16_t rear_left   :12; // kPa
    uint16_t rear_right  :12; // kPa
    uint16_t spare       :12; // kPa
    uint16_t :4;
    void setFrontLeftKPa(int kpa) { front_left = setPressureKPa(kpa); }
    void setFrontRightKPa(int kpa) { front_right = setPressureKPa(kpa); }
    void setRearLeftKPa(int kpa) { rear_left = setPressureKPa(kpa); }
    void setRearRightKPa(int kpa) { rear_right = setPressureKPa(kpa); }
    void setSpareKPa(int kpa) { spare = setPressureKPa(kpa); }
    void setFrontLeftKPa(float kpa) { front_left = setPressureKPa(kpa); }
    void setFrontRightKPa(float kpa) { front_right = setPressureKPa(kpa); }
    void setRearLeftKPa(float kpa) { rear_left = setPressureKPa(kpa); }
    void setRearRightKPa(float kpa) { rear_right = setPressureKPa(kpa); }
    void setSpareKPa(float kpa) { spare = setPressureKPa(kpa); }
    bool frontLeftValid() const { return pressureValid(front_left); }
    bool frontRightValid() const { return pressureValid(front_right); }
    bool rearLeftValid() const { return pressureValid(rear_left); }
    bool rearRightValid() const { return pressureValid(rear_right); }
    bool spareValid() const { return pressureValid(spare); }
    float frontLeftKPa() const { return pressureKPa(front_left); }
    float frontRightKPa() const { return pressureKPa(front_right); }
    float rearLeftKPa() const { return pressureKPa(rear_left); }
    float rearRightKPa() const { return pressureKPa(rear_right); }
    float spareKPa() const { return pressureKPa(spare); }
    void reset() {
        memset(this, 0x00, sizeof(*this));
        front_left = UNKNOWN;
        front_right = UNKNOWN;
        rear_left = UNKNOWN;
        rear_right = UNKNOWN;
        spare = UNKNOWN;
    }
private:
    static uint16_t setPressureKPa(int kpa) {
        if (kpa >= 0) {
            return std::clamp<int>(kpa, 0, MAX);
        } else {
            return UNKNOWN;
        }
    }
    static uint16_t setPressureKPa(float kpa) {
        if (std::isfinite(kpa)) {
            return std::clamp<float>(kpa, 0, MAX);
        } else {
            return UNKNOWN;
        }
    }
    static bool pressureValid(const uint16_t &x) {
        return x != UNKNOWN;
    }
    static float pressureKPa(const uint16_t &x) {
        if (pressureValid(x)) {
            return x;
        }
        return NAN;
    }
};
static_assert(8 == sizeof(MsgTirePressure));

struct MsgFuelLevel {
    static constexpr uint32_t ID = 0x381;
    static constexpr size_t PERIOD_MS = 500;
    static constexpr size_t TIMEOUT_MS = 2500;
    uint16_t fuel_level :10; // 0.1 %
    uint8_t :3;
    uint16_t fuel_range :11; // km
    uint32_t odometer :24; // 0.1 km
    uint8_t :6;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        fuel_level = UINT16_MAX >> 6;
        fuel_range = UINT16_MAX >> 5;
        odometer = UINT32_MAX >> 8;
        rc = save;
    }
    void setFuelLevelPercent(float pc) {
        if (std::isfinite(pc)) {
            fuel_level = std::clamp<float>(pc / 0.1f, 0, (UINT16_MAX >> 6) - 1);
        } else {
            fuel_level = UINT16_MAX >> 6;
        }
    }
    float fuelLevelPercent() const {
        return fuel_level != UINT16_MAX >> 6 ? fuel_level * 0.1f : NAN;
    }
    void setFuelRangeKm(uint16_t km) {
        if (km != UINT16_MAX) {
            fuel_range = std::clamp<uint16_t>(km, 0, (UINT16_MAX >> 5) - 1);
        } else {
            fuel_range = UINT16_MAX >> 5;
        }
    }
    void setFuelRangeKm(float km) {
        if (std::isfinite(km)) {
            fuel_range = std::clamp<float>(km, 0, (UINT16_MAX >> 5) - 1);
        } else {
            fuel_range = UINT16_MAX >> 5;
        }
    }
    float fuelRangeKm() const {
        return fuel_range != UINT16_MAX >> 5 ? fuel_range : NAN;
    }
    void setOdometerKmX10(uint32_t km) {
        if (km != UINT32_MAX) {
            odometer = std::clamp<uint32_t>(km, 0, (UINT32_MAX >> 8) - 1);
        } else {
            odometer = UINT32_MAX >> 8;
        }
    }
    void setOdometerKm(float km) {
        if (std::isfinite(km)) {
            odometer = std::clamp<float>(km * 10, 0, (UINT32_MAX >> 8) - 1);
        } else {
            odometer = UINT32_MAX >> 8;
        }
    }
    bool odometerValid() const {
        return odometer != UINT32_MAX >> 8;
    }
    float odometerKm() const {
        return odometerValid() ? odometer * 0.1f : NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(8 == sizeof(MsgFuelLevel));

struct MsgTrafficSignInfo {
    static constexpr uint32_t ID = 0x382;
    static constexpr size_t PERIOD_MS = 1000;
    static constexpr size_t TIMEOUT_MS = 2500;
    enum class Status : uint8_t {
        Unknown = 0,
        Off = 1,
        Active = 2,
        Error = 3,
    };
    enum class Unit : uint8_t {
        Unknown = 0,
        Kph = 1,
        Mph = 2,
    };
    enum class Limit : uint8_t {
        Unknown = 0x00,
        NoLimit = 0xFF,
    };
    Status status :2;
    uint8_t camera_used :1;
    uint8_t navigation_used :1;
    uint8_t :2;
    Unit speed_units :2;
    Limit speed_limit;
    uint8_t :6;
    uint8_t rc :2;
    uint8_t crc;
    void reset() {
        uint8_t save = rc;
        memset(this, 0x00, sizeof(*this));
        rc = save;
    }
    float speedLimit() const {
        switch (speed_limit) {
            case Limit::Unknown: return NAN;
            case Limit::NoLimit: return INFINITY;
            default: return (float)speed_limit;
        }
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validRc(uint8_t rc) const {
        return rc != this->rc;
    }
};
static_assert(4 == sizeof(MsgTrafficSignInfo));

struct MsgGpsLatLong {
    static constexpr uint32_t ID = 0x390;
    static constexpr size_t PERIOD_MS = 1000;
    static constexpr size_t TIMEOUT_MS = 3500;
    int32_t latitude :28;  //  8e-7 deg,  -90 to 90
    int32_t longitude :28; // 16e-7 deg, -180 to 180
    uint8_t crc;
    void reset() {
        latitude = INT32_MIN >> 4;
        longitude = INT32_MIN >> 4;
        crc = 0;
    }
    void setLatitudeDeg(double deg) {
        if (std::isfinite(deg)) {
            latitude = std::clamp<double>(std::round(deg / 8e-7), -(INT32_MAX >> 4), INT32_MAX >> 4);
        } else {
            latitude = INT32_MIN >> 4;
        }
    }
    void setLongitudeDeg(double deg) {
        if (std::isfinite(deg)) {
            longitude = std::clamp<double>(std::round(deg / 16e-7), -(INT32_MAX >> 4), INT32_MAX >> 4);
        } else {
            longitude = INT32_MIN >> 4;
        }
    }
    bool latitudeValid() const {
        return latitude != INT32_MIN >> 4;
    }
    bool longitudeValid() const {
        return longitude != INT32_MIN >> 4;
    }
    double latitudeDeg() const {
        return latitudeValid() ? latitude * 8e-7 : NAN;
    }
    double longitudeDeg() const {
        return longitudeValid() ? longitude * 16e-7 : NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(8 == sizeof(MsgGpsLatLong));

struct MsgGpsAltitude {
    static constexpr uint32_t ID = 0x391;
    static constexpr size_t PERIOD_MS = 1000;
    static constexpr size_t TIMEOUT_MS = 3500;
    int16_t altitude; // 0.25 m
    uint16_t heading; // 0.01 deg
    uint16_t speed :11; // 0.25 kph
    uint8_t num_sats :5; // Number of satellites
    uint8_t :8;
    uint8_t crc;
    void reset() {
        memset(this, 0x00, sizeof(*this));
        altitude = INT16_MIN;
        heading = UINT16_MAX;
        speed = UINT16_MAX >> 5;
        num_sats = 0;
    }
    void setAltitudeM(float m) {
        if (std::isfinite(m)) {
            altitude = std::clamp<float>(std::round(m / 0.25f), -INT16_MAX, INT16_MAX);
        } else {
            altitude = INT16_MIN;
        }
    }
    bool altitudeValid() const {
        return altitude != INT16_MIN;
    }
    float altitudeM() const {
        return altitudeValid() ? altitude * 0.25f : NAN;
    }
    void setHeadingDeg(float deg) {
        if (std::isfinite(deg)) {
            heading = std::clamp<float>(std::round(fmodPos(deg, 360) / 0.01f), 0, UINT16_MAX - 1);
        } else {
            heading = UINT16_MAX;
        }
    }
    bool headingValid() const {
        return heading != UINT16_MAX;
    }
    float headingDeg() const {
        return headingValid() ? heading * 0.01f : NAN;
    }
    void setSpeedKph(float kph) {
        if (std::isfinite(kph)) {
            speed = std::clamp<float>(std::round(kph / 0.25f), 0, (UINT16_MAX >> 5) - 1);
        } else {
            speed = UINT16_MAX >> 5;
        }
    }
    bool speedValid() const {
        return speed != UINT16_MAX >> 5;
    }
    float speedKph() const {
        return speedValid() ? speed * 0.25f : NAN;
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
private:
    static float fmodPos(float a, float b) {
        float x = std::fmod(a, b);
        return x >= 0 ? x : x + b;
    }
};
static_assert(8 == sizeof(MsgGpsAltitude));

struct MsgGpsTime {
    static constexpr uint32_t ID = 0x392;
    static constexpr size_t PERIOD_MS = 1000;
    static constexpr size_t TIMEOUT_MS = 3500;
    uint8_t utc_year_2000 :7; // Years since 2000
    uint8_t valid :1;
    uint8_t utc_month :4; // 0-11 -> 1-12
    uint8_t :4;
    uint8_t utc_day :5; // 0-30 -> 1-31
    uint8_t :3;
    uint8_t utc_hours :5; // 0-23
    uint8_t :3;
    uint8_t utc_minutes :6; // 0-59
    uint8_t :2;
    uint8_t utc_seconds :6; // 0-59
    uint8_t :2;
    uint8_t :8;
    uint8_t crc;
    void reset() {
        memset(this, 0x00, sizeof(*this));
    }
    void setCrc() {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        crc = crc8(ID, this, offsetof(typeof(*this), crc));
    }
    bool validCrc() const {
        static_assert(crc8(ID, MSG_NULL, offsetof(typeof(*this), crc)) != 0x00);
        return crc == crc8(ID, this, offsetof(typeof(*this), crc));
    }
};
static_assert(8 == sizeof(MsgGpsTime));

struct MsgEcuInfo {
    static constexpr size_t PERIOD_MS = 200;
    enum class Mux : uint8_t {
        Version      = 0x00,
        Firmware     = 0x01,
        CfgHash      = 0x04,
        MonCheck     = 0x06,
        MacAddr      = 0x08,
        License0     = 0x10, // Feature 0
        License1     = 0x11, // Feature 1
        License2     = 0x12, // Feature 2
        License3     = 0x13, // Feature 3
        License4     = 0x14, // Feature 4
        License5     = 0x15, // Feature 5
        License6     = 0x16, // Feature 6
        License7     = 0x17, // Feature 7
        LicenseDate0 = 0x40,
        LicenseDate1 = 0x41,
        BuildDate0   = 0x48,
        BuildDate1   = 0x49,
        VIN0         = 0x50,
        VIN1         = 0x51,
        VIN2         = 0x52,
        Logging      = 0x60,
        DateTime     = 0x61,
        Temperature  = 0x62,
        Startup      = 0xFF,
    };
    enum class Match : uint8_t {
        Unknown = 0,
        Match = 1,
        Mismatch = 2,
    };
    static constexpr Match mergeMatch(Match a, Match b) {
        if (a == Match::Mismatch || b == Match::Mismatch) {
            return Match::Mismatch;
        }
        if (a == Match::Unknown || b == Match::Unknown) {
            return Match::Unknown;
        }
        return Match::Match;
    }
    Mux mux;
    union {
        struct {
            uint8_t platform;
            uint16_t major;
            uint16_t minor;
            uint16_t build;
        } version;
        struct {
            char hw_rev; // ASCII
            uint8_t boot_major;
            uint8_t boot_minor;
            uint32_t app_signature;
        } firmware;
        struct {
            uint8_t count_modified;
            uint8_t count_configured;
            uint8_t nvm_blank :1;
            uint8_t nvm_write_pending :1;
            uint8_t :6;
            uint32_t hash;
        } cfg;
        struct {
            Match match_fw :2;
            Match match_cfg :2;
            uint8_t :4;
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
        } monchk;
        struct {
            uint8_t addr0;
            uint8_t addr1;
            uint8_t addr2;
            uint8_t addr3;
            uint8_t addr4;
            uint8_t addr5;
            uint8_t :8;
        } mac;
        struct {
            uint8_t ready :1;
            uint8_t enabled :1;
            uint8_t trial :1;
            uint8_t :5;
            uint8_t :8;
            uint8_t :8;
            uint16_t trials_used;
            uint16_t trials_left;
        } license;
        struct {
            char date0;
            char date1;
            char date2;
            char date3;
            char date4;
            char date5;
            char date6;
        } ldate0;
        struct {
            char date7;
            char date8;
            char date9;
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
        } ldate1;
        struct {
            char date0;
            char date1;
            char date2;
            char date3;
            char date4;
            char date5;
            char date6;
        } bdate0;
        struct {
            char date7;
            char date8;
            char date9;
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
        } bdate1;
        struct {
            char vin00;
            char vin01;
            char vin02;
            char vin03;
            char vin04;
            char vin05;
            char vin06;
        } vin0;
        struct {
            char vin07;
            char vin08;
            char vin09;
            char vin10;
            char vin11;
            char vin12;
            char vin13;
            unsigned int modelYear() const {
                switch (vin09) {
                    case 'A': return 2010;
                    case 'B': return 2011;
                    case 'C': return 2012;
                    case 'D': return 2013;
                    case 'E': return 2014;
                    case 'F': return 2015;
                    case 'G': return 2016;
                    case 'H': return 2017;
                    case 'J': return 2018;
                    case 'K': return 2019;
                    case 'L': return 2020;
                    case 'M': return 2021;
                    case 'N': return 2022;
                    case 'P': return 2023;
                    case 'R': return 2024;
                    case 'S': return 2025;
                    case 'T': return 2026;
                    case 'V': return 2027;
                    case 'W': return 2028;
                    case 'X': return 2029;
                    case 'Y': return 2030;
                    case '1': return 2031;
                    case '2': return 2032;
                    case '3': return 2033;
                    case '4': return 2034;
                    case '5': return 2035;
                    case '6': return 2036;
                    case '7': return 2037;
                    case '8': return 2038;
                    case '9': return 2039;
                    default: return 0;
                }
            }
        } vin1;
        struct {
            char vin14;
            char vin15;
            char vin16;
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
        } vin2;
        struct {
            uint8_t fault :1;
            uint8_t filesystem :1;
            uint8_t :6;
            uint8_t :8;
            uint8_t :8;
            uint32_t :8;
            uint32_t filename :24; // "000000.dbw", 0xFFFFFF for None
            bool validFilename() const {
                return filename != 0xFFFFFFu;
            }
        } logging;
        struct {
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
            uint32_t timestamp;
        } datetime;
        struct {
            uint8_t ecu_temp;   // 1 degC, -40 to 214 degC
            uint8_t board_temp; // 1 degC, -40 to 214 degC
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
            uint8_t :8;
            void setEcuTempDegC(float deg_c) {
                if (std::isfinite(deg_c)) {
                    ecu_temp = std::clamp<float>(deg_c + 40, 0, UINT8_MAX - 1);
                } else {
                    ecu_temp = UINT8_MAX;
                }
            }
            void setEcuTempDegC(int deg_c) {
                ecu_temp = std::clamp<int>(deg_c + 40, 0, UINT8_MAX - 1);
            }
            bool ecuTempValid() const {
                return ecu_temp != UINT8_MAX;
            }
            float ecuTempDegC() const {
                if (ecuTempValid()) {
                    return ecu_temp - 40;
                }
                return NAN;
            }
            void setBoardTempDegC(float deg_c) {
                if (std::isfinite(deg_c)) {
                    board_temp = std::clamp<float>(deg_c + 40, 0, UINT8_MAX - 1);
                } else {
                    board_temp = UINT8_MAX;
                }
            }
            void setBoardTempDegC(int deg_c) {
                board_temp = std::clamp<int>(deg_c + 40, 0, UINT8_MAX - 1);
            }
            bool boardTempValid() const {
                return board_temp != UINT8_MAX;
            }
            float boardTempDegC() const {
                if (boardTempValid()) {
                    return board_temp - 40;
                }
                return NAN;
            }
        } temperature;
        struct {
        } startup;
    };
    void reset() {
        memset(this, 0x00, sizeof(*this));
    }
};
static_assert(8 == sizeof(MsgEcuInfo));
struct MsgEcuInfoGateway  : public MsgEcuInfo { static constexpr uint32_t ID = 0x6C0; };
struct MsgEcuInfoSteer    : public MsgEcuInfo { static constexpr uint32_t ID = 0x6C1; };
struct MsgEcuInfoBrake    : public MsgEcuInfo { static constexpr uint32_t ID = 0x6C2; };
struct MsgEcuInfoThrottle : public MsgEcuInfo { static constexpr uint32_t ID = 0x6C3; };
struct MsgEcuInfoShift    : public MsgEcuInfo { static constexpr uint32_t ID = 0x6C4; };
struct MsgEcuInfoBOO      : public MsgEcuInfo { static constexpr uint32_t ID = 0x6C5; };
struct MsgEcuInfoMonitor  : public MsgEcuInfo { static constexpr uint32_t ID = 0x6C6; };
struct MsgEcuInfoThrtlMon : public MsgEcuInfo { static constexpr uint32_t ID = 0x6C7; };
struct MsgEcuInfoSteerMon : public MsgEcuInfo { static constexpr uint32_t ID = 0x6C8; };
struct MsgEcuInfoMisc     : public MsgEcuInfo { static constexpr uint32_t ID = 0x6C9; };

struct MsgEcuDiagReq { // ISO-TP
    enum class MsgId : uint8_t {
        Info       = 0x00,
        Reboot     = 0x01,
        Bootloader = 0x02,
    };
    union {
        MsgId msg_id;
    };
};
struct MsgEcuDiagRsp { // ISO-TP
    enum class MsgId : uint8_t {
        Reboot     = 0x01,
        Bootloader = 0x02,
        Response   = 0xFF,
    };
    union {
        MsgId msg_id;
        struct {
            MsgId msg_id;
            uint8_t :8;
            uint16_t version_major;
            uint16_t version_minor;
            uint16_t version_build;
        } info;
    };
};
struct MsgEcuDiagReqGateway  : public MsgEcuDiagReq { static constexpr uint32_t ID = 0x6E0; };
struct MsgEcuDiagRspGateway  : public MsgEcuDiagRsp { static constexpr uint32_t ID = 0x6E1; };
struct MsgEcuDiagReqSteer    : public MsgEcuDiagReq { static constexpr uint32_t ID = 0x6E2; };
struct MsgEcuDiagRspSteer    : public MsgEcuDiagRsp { static constexpr uint32_t ID = 0x6E3; };
struct MsgEcuDiagReqBrake    : public MsgEcuDiagReq { static constexpr uint32_t ID = 0x6E4; };
struct MsgEcuDiagRspBrake    : public MsgEcuDiagRsp { static constexpr uint32_t ID = 0x6E5; };
struct MsgEcuDiagReqThrottle : public MsgEcuDiagReq { static constexpr uint32_t ID = 0x6E6; };
struct MsgEcuDiagRspThrottle : public MsgEcuDiagRsp { static constexpr uint32_t ID = 0x6E7; };
struct MsgEcuDiagReqShift    : public MsgEcuDiagReq { static constexpr uint32_t ID = 0x6E8; };
struct MsgEcuDiagRspShift    : public MsgEcuDiagRsp { static constexpr uint32_t ID = 0x6E9; };
struct MsgEcuDiagReqBOO      : public MsgEcuDiagReq { static constexpr uint32_t ID = 0x6EA; };
struct MsgEcuDiagRspBOO      : public MsgEcuDiagRsp { static constexpr uint32_t ID = 0x6EB; };
struct MsgEcuDiagReqMonitor  : public MsgEcuDiagReq { static constexpr uint32_t ID = 0x6EC; };
struct MsgEcuDiagRspMonitor  : public MsgEcuDiagRsp { static constexpr uint32_t ID = 0x6ED; };
struct MsgEcuDiagReqThrtlMon : public MsgEcuDiagReq { static constexpr uint32_t ID = 0x6EE; };
struct MsgEcuDiagRspThrtlMon : public MsgEcuDiagRsp { static constexpr uint32_t ID = 0x6EF; };
struct MsgEcuDiagReqSteerMon : public MsgEcuDiagReq { static constexpr uint32_t ID = 0x6F0; };
struct MsgEcuDiagRspSteerMon : public MsgEcuDiagRsp { static constexpr uint32_t ID = 0x6F1; };
struct MsgEcuDiagReqMisc     : public MsgEcuDiagReq { static constexpr uint32_t ID = 0x6F2; };
struct MsgEcuDiagRspMisc     : public MsgEcuDiagRsp { static constexpr uint32_t ID = 0x6F3; };

struct MsgEcuBootReq {}; // ISO-TP
struct MsgEcuBootRsp {}; // ISO-TP
struct MsgEcuBootReqGateway  : public MsgEcuBootReq { static constexpr uint32_t ID = 0x700; };
struct MsgEcuBootRspGateway  : public MsgEcuBootRsp { static constexpr uint32_t ID = 0x701; };
struct MsgEcuBootReqSteer    : public MsgEcuBootReq { static constexpr uint32_t ID = 0x702; };
struct MsgEcuBootRspSteer    : public MsgEcuBootRsp { static constexpr uint32_t ID = 0x703; };
struct MsgEcuBootReqBrake    : public MsgEcuBootReq { static constexpr uint32_t ID = 0x704; };
struct MsgEcuBootRspBrake    : public MsgEcuBootRsp { static constexpr uint32_t ID = 0x705; };
struct MsgEcuBootReqThrottle : public MsgEcuBootReq { static constexpr uint32_t ID = 0x706; };
struct MsgEcuBootRspThrottle : public MsgEcuBootRsp { static constexpr uint32_t ID = 0x707; };
struct MsgEcuBootReqShift    : public MsgEcuBootReq { static constexpr uint32_t ID = 0x708; };
struct MsgEcuBootRspShift    : public MsgEcuBootRsp { static constexpr uint32_t ID = 0x709; };
struct MsgEcuBootReqBOO      : public MsgEcuBootReq { static constexpr uint32_t ID = 0x70A; };
struct MsgEcuBootRspBOO      : public MsgEcuBootRsp { static constexpr uint32_t ID = 0x70B; };
struct MsgEcuBootReqMonitor  : public MsgEcuBootReq { static constexpr uint32_t ID = 0x70C; };
struct MsgEcuBootRspMonitor  : public MsgEcuBootRsp { static constexpr uint32_t ID = 0x70D; };
struct MsgEcuBootReqThrtlMon : public MsgEcuBootReq { static constexpr uint32_t ID = 0x70E; };
struct MsgEcuBootRspThrtlMon : public MsgEcuBootRsp { static constexpr uint32_t ID = 0x70F; };
struct MsgEcuBootReqSteerMon : public MsgEcuBootReq { static constexpr uint32_t ID = 0x710; };
struct MsgEcuBootRspSteerMon : public MsgEcuBootRsp { static constexpr uint32_t ID = 0x711; };
struct MsgEcuBootReqMisc     : public MsgEcuBootReq { static constexpr uint32_t ID = 0x712; };
struct MsgEcuBootRspMisc     : public MsgEcuBootRsp { static constexpr uint32_t ID = 0x713; };

#pragma pack(pop) // Undo packing


// Verify signedness of bitfields
static_assert(std::is_signed<typeof(MsgSteerReport1::torque)>());
static_assert(std::is_signed<typeof(MsgSteerReport1::angle)>());
static_assert(std::is_signed<typeof(MsgSteerOffset::angle)>());
static_assert(std::is_signed<typeof(MsgThrtlOffset::offset_raw)>());
static_assert(std::is_signed<typeof(MsgGpsLatLong::latitude)>());
static_assert(std::is_signed<typeof(MsgGpsLatLong::longitude)>());
static_assert(std::is_unsigned<typeof(MsgThrtlInfo::accel_pedal_pc)>());
static_assert(std::is_unsigned<typeof(MsgBrakeDual::pressure_in_1)>());
static_assert(std::is_unsigned<typeof(MsgSteerInfo::override_torque_threshold)>());

// Verify that IDs are unique and in the desired order of priorities (unit test)
static constexpr std::array<uint32_t, 142> IDS {
    // Primary reports
    MsgSteerReport1::ID,
    MsgSteerReport1Legacy::ID,
    MsgBrakeReport1::ID,
    MsgThrtlReport1::ID,
    MsgGearReport1::ID,
    MsgMonitorReport1::ID,
    MsgSystemReport::ID,
    // Primary sensors
    MsgVehicleVelocity::ID,
    MsgThrtlInfo::ID,
    MsgBrakeInfo::ID,
    MsgPropulsionInfo::ID,
    MsgSteerOffsetLegacy::ID,
    MsgSteerInfo::ID,
    MsgSteerOffset::ID,
    MsgThrtlOffset::ID,
    // Commands (remote control)
    MsgSteerCmdRmt::ID,
    MsgBrakeCmdRmt::ID,
    MsgThrtlCmdRmt::ID,
    MsgGearCmdRmt::ID,
    // Commands (user)
    MsgSteerCmdUsr::ID,
    MsgBrakeCmdUsr::ID,
    MsgThrtlCmdUsr::ID,
    MsgGearCmdUsr::ID,
    MsgMonitorCmd::ID,
    MsgSystemCmd::ID,
    // Commands (ULC)
    MsgBrakeCmdUlc::ID,
    MsgThrtlCmdUlc::ID,
    MsgGearCmdUlc::ID,
    // ULC
    MsgUlcReport::ID,
    MsgUlcCmd::ID,
    MsgUlcCfg::ID,
    // Secondary sensors
    MsgAccel::ID,
    MsgGyro::ID,
    MsgWheelSpeedRad::ID,
    MsgWheelPosition::ID,
    MsgWheelSpeedKph::ID,
    MsgMonitorThrtl::ID,
    MsgBrakeDual::ID,
    MsgBrakeAir::ID,
    MsgSteerTorqueOut::ID,
    MsgSteerAngleSensor::ID,
    // Misc
    MsgMiscCmd::ID,
    MsgTurnSignalCmd::ID,
    MsgTurnSignalReport::ID,
    MsgMiscReport1::ID,
    MsgMiscReport2::ID,
    MsgDriveModeCmd::ID,
    MsgDriveModeReport1::ID,
    MsgDriverAssist::ID,
    MsgBattery::ID,
    MsgBatteryTraction::ID,
    MsgEyeTracker::ID,
    MsgGpioGatewayCmd::ID,
    MsgGpioGatewayReport::ID,
    MsgGpioShiftCmd::ID,
    MsgGpioShiftReport::ID,
    MsgGpioMiscCmd::ID,
    MsgGpioMiscReport::ID,
    MsgRemoteReport::ID,
    MsgMiscReport3::ID,
    MsgSteerFordLmc2Cmd::ID,
    MsgSteerFordLad1Cmd::ID,
    MsgSteerFordLmc2Oem::ID,
    MsgSteerFordLad1Oem::ID,
    MsgSteerFordLad3::ID,
    // Secondary reports
    MsgSteerReport2::ID,
    MsgBrakeReport2::ID,
    MsgThrtlReport2::ID,
    MsgGearReport2::ID,
    MsgMonitorReport2::ID,
    MsgDriveModeReport2::ID,
    MsgSteerReport3::ID,
    MsgBrakeReport3::ID,
    MsgThrtlReport3::ID,
    MsgGearReport3::ID,
    MsgMonitorReport3::ID,
    MsgSteerParamHash::ID,
    MsgBrakeParamHash::ID,
    MsgThrtlParamHash::ID,
    MsgGearParamHash::ID,
    MsgSystemParamHash::ID,
    // Reserved
    MsgReserved1::ID,
    MsgReserved2::ID,
    MsgReserved3::ID,
    MsgReservedDebug::ID,
    // Other sensors
    MsgTirePressure::ID,
    MsgFuelLevel::ID,
    MsgTrafficSignInfo::ID,
    MsgGpsLatLong::ID,
    MsgGpsAltitude::ID,
    MsgGpsTime::ID,
    MsgMonitorSteerRateDebug::ID,
    // ECU info
    MsgEcuInfoGateway::ID,
    MsgEcuInfoSteer::ID,
    MsgEcuInfoBrake::ID,
    MsgEcuInfoThrottle::ID,
    MsgEcuInfoShift::ID,
    MsgEcuInfoBOO::ID,
    MsgEcuInfoMonitor::ID,
    MsgEcuInfoThrtlMon::ID,
    MsgEcuInfoSteerMon::ID,
    MsgEcuInfoMisc::ID,
    // ECU diagnostic
    MsgEcuDiagReqGateway::ID,
    MsgEcuDiagRspGateway::ID,
    MsgEcuDiagReqSteer::ID,
    MsgEcuDiagRspSteer::ID,
    MsgEcuDiagReqBrake::ID,
    MsgEcuDiagRspBrake::ID,
    MsgEcuDiagReqThrottle::ID,
    MsgEcuDiagRspThrottle::ID,
    MsgEcuDiagReqShift::ID,
    MsgEcuDiagRspShift::ID,
    MsgEcuDiagReqBOO::ID,
    MsgEcuDiagRspBOO::ID,
    MsgEcuDiagReqMonitor::ID,
    MsgEcuDiagRspMonitor::ID,
    MsgEcuDiagReqThrtlMon::ID,
    MsgEcuDiagRspThrtlMon::ID,
    MsgEcuDiagReqSteerMon::ID,
    MsgEcuDiagRspSteerMon::ID,
    MsgEcuDiagReqMisc::ID,
    MsgEcuDiagRspMisc::ID,
    // ECU bootloading
    MsgEcuBootReqGateway::ID,
    MsgEcuBootRspGateway::ID,
    MsgEcuBootReqSteer::ID,
    MsgEcuBootRspSteer::ID,
    MsgEcuBootReqBrake::ID,
    MsgEcuBootRspBrake::ID,
    MsgEcuBootReqThrottle::ID,
    MsgEcuBootRspThrottle::ID,
    MsgEcuBootReqShift::ID,
    MsgEcuBootRspShift::ID,
    MsgEcuBootReqBOO::ID,
    MsgEcuBootRspBOO::ID,
    MsgEcuBootReqMonitor::ID,
    MsgEcuBootRspMonitor::ID,
    MsgEcuBootReqThrtlMon::ID,
    MsgEcuBootRspThrtlMon::ID,
    MsgEcuBootReqSteerMon::ID,
    MsgEcuBootRspSteerMon::ID,
    MsgEcuBootReqMisc::ID,
    MsgEcuBootRspMisc::ID,
};
template <typename T, size_t N>
static constexpr bool _is_sorted_unique(const std::array<T, N> &arr) {
    for (size_t i = 1; i < arr.size(); i++) {
        if (arr[i-1] >= arr[i]) {
            return false;
        }
    }
    return true;
}
static_assert(_is_sorted_unique(IDS));

} // namespace ds_dbw_can

#if defined(__STRICT_ANSI__) || defined(_MSVC_LANG)
#undef typeof
#endif
#ifdef M_PI_DBW
#undef M_PI_DBW
#undef M_PI
#endif
