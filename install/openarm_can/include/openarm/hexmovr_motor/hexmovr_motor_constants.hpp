// Copyright 2025 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <cstdint>

namespace openarm::hexmovr_motor {

inline constexpr uint32_t BROADCAST_ADDRESS = 0x00;
inline constexpr uint32_t COMMON_ADDRESS = 0xFF;
inline constexpr uint32_t HOST_COMMAND_OFFSET = 0x100;
inline constexpr uint32_t MIT_COMMAND_OFFSET = 0x400;
inline constexpr double COUNTS_PER_REVOLUTION = 16384.0;

enum class Command : uint8_t {
    REBOOT = 0x00,
    READ_VERSION = 0xA0,
    READ_CURRENT = 0xA1,
    READ_VELOCITY = 0xA2,
    READ_POSITION = 0xA3,
    READ_FAST_STATE = 0xA4,
    READ_STATUS = 0xAE,
    CLEAR_ERROR = 0xAF,
    READ_MOTOR_PARAM = 0xB0,
    SET_ZERO = 0xB1,
    POSITION_MAX_SPEED = 0xB2,
    MAX_Q_CURRENT = 0xB3,
    CURRENT_SLOPE = 0xB4,
    VELOCITY_ACCELERATION = 0xB5,
    POSITION_KP = 0xB6,
    POSITION_KI = 0xB7,
    VELOCITY_KP = 0xB8,
    VELOCITY_KI = 0xB9,
    DEVICE_ADDRESS = 0xBA,
    CURRENT_CONTROL = 0xC0,
    VELOCITY_CONTROL = 0xC1,
    ABSOLUTE_POSITION_CONTROL = 0xC2,
    RELATIVE_POSITION_CONTROL = 0xC3,
    RETURN_TO_ZERO = 0xC4,
    CAN_TIMEOUT = 0xCD,
    BRAKE_CONTROL = 0xCE,
    FREE_MOTOR = 0xCF,
    TRAPEZOID_ACCELERATION = 0xD0,
    TRAPEZOID_DECELERATION = 0xD1,
    POSITION_FILTER_BANDWIDTH = 0xD5,
    POSITION_FILTER_INERTIA = 0xD6,
    POSITION_FILTER_FEEDFORWARD_CURRENT = 0xD7,
    TRAPEZOID_POSITION_CONTROL = 0xDA,
    POSITION_FILTER_CONTROL = 0xDC,
    MIT_LIMITS = 0xF0,
    MIT_STATE = 0xF1,
};

enum class RunMode : uint8_t {
    OFF = 0,
    VOLTAGE = 1,
    CURRENT = 2,
    VELOCITY = 3,
    POSITION = 4,
};

enum class BrakeState : uint8_t {
    OPEN = 0x00,
    CLOSED = 0x01,
    UNKNOWN = 0xFF,
};

enum class BrakeCommand : uint8_t {
    OPEN = 0x00,
    CLOSE = 0x01,
    READ = 0xFF,
};

enum class ControlParam : uint8_t {
    POSITION_MAX_SPEED = 0xB2,
    MAX_Q_CURRENT = 0xB3,
    CURRENT_SLOPE = 0xB4,
    VELOCITY_ACCELERATION = 0xB5,
    POSITION_KP = 0xB6,
    POSITION_KI = 0xB7,
    VELOCITY_KP = 0xB8,
    VELOCITY_KI = 0xB9,
};

enum class PositionType : uint8_t {
    ABSOLUTE = 0x00,
    RELATIVE = 0x01,
};

enum class AdvancedParam : uint8_t {
    TRAPEZOID_ACCELERATION = 0xD0,
    TRAPEZOID_DECELERATION = 0xD1,
    POSITION_FILTER_BANDWIDTH = 0xD5,
    POSITION_FILTER_INERTIA = 0xD6,
    POSITION_FILTER_FEEDFORWARD_CURRENT = 0xD7,
};

struct MITLimits {
    double position_max_rad = 95.5;
    double velocity_max_rad_s = 45.0;
    double torque_max_nm = 18.0;
};

}  // namespace openarm::hexmovr_motor
