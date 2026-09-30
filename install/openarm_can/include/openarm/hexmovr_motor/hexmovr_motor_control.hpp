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
#include <vector>

#include "hexmovr_motor.hpp"
#include "hexmovr_motor_constants.hpp"

namespace openarm::hexmovr_motor {

struct CANPacket {
    uint32_t send_can_id;
    std::vector<uint8_t> data;
};

struct MITParam {
    double kp;
    double kd;
    double q;
    double dq;
    double tau;
};

struct CANTimeoutParam {
    bool enabled;
    uint16_t timeout_ms;
    uint8_t action_flags;
};

struct StatusResult {
    MotorState state;
    bool valid;
};

class CanPacketEncoder {
public:
    static CANPacket create_read_version_command(const Motor& motor);
    static CANPacket create_read_current_command(const Motor& motor);
    static CANPacket create_read_velocity_command(const Motor& motor);
    static CANPacket create_read_position_command(const Motor& motor);
    static CANPacket create_read_status_command(const Motor& motor);
    static CANPacket create_read_fast_state_command(const Motor& motor);
    static CANPacket create_read_can_timeout_command(const Motor& motor);
    static CANPacket create_write_can_timeout_command(const Motor& motor,
                                                      const CANTimeoutParam& timeout_param);
    static CANPacket create_brake_control_command(const Motor& motor, BrakeCommand command);
    static CANPacket create_read_motor_param_command(const Motor& motor);
    static CANPacket create_read_control_param_command(const Motor& motor, ControlParam param);
    static CANPacket create_write_control_param_command(const Motor& motor, ControlParam param,
                                                        double value);
    static CANPacket create_read_device_address_command(const Motor& motor);
    static CANPacket create_write_device_address_command(const Motor& motor, uint8_t device_address);
    static CANPacket create_read_advanced_param_command(const Motor& motor, AdvancedParam param);
    static CANPacket create_write_advanced_param_command(const Motor& motor, AdvancedParam param,
                                                         double value);
    static CANPacket create_clear_error_command(const Motor& motor);
    static CANPacket create_set_zero_command(const Motor& motor);
    static CANPacket create_free_motor_command(const Motor& motor);
    static CANPacket create_current_control_command(const Motor& motor, double current_a);
    static CANPacket create_velocity_control_command(const Motor& motor, double velocity_rad_s);
    static CANPacket create_absolute_position_command(const Motor& motor, double position_rad);
    static CANPacket create_relative_position_command(const Motor& motor, double position_rad);
    static CANPacket create_return_to_zero_command(const Motor& motor);
    static CANPacket create_trapezoid_position_command(const Motor& motor, PositionType type,
                                                       double position_rad);
    static CANPacket create_position_filter_command(const Motor& motor, PositionType type,
                                                    double position_rad);
    static CANPacket create_read_mit_limits_command(const Motor& motor);
    static CANPacket create_write_mit_limits_command(const Motor& motor, const MITLimits& limits);
    static CANPacket create_read_mit_state_command(const Motor& motor);
    static CANPacket create_mit_control_command(const Motor& motor, const MITParam& mit_param);

private:
    static CANPacket create_simple_command(const Motor& motor, Command command);
    static uint32_t host_command_id(uint32_t send_can_id);
    static uint32_t mit_command_id(uint32_t send_can_id);
    static void append_int32_le(std::vector<uint8_t>& data, int32_t value);
    static void append_uint16_le(std::vector<uint8_t>& data, uint16_t value);
    static void append_uint32_le(std::vector<uint8_t>& data, uint32_t value);
    static void append_float_le(std::vector<uint8_t>& data, float value);
    static uint16_t double_to_uint(double value, double min, double max, int bits);
    static double limit_min_max(double value, double min, double max);
};

class CanPacketDecoder {
public:
    static StatusResult parse_packet(const Motor& motor, const std::vector<uint8_t>& data);
    static StatusResult parse_version_data(const std::vector<uint8_t>& data);
    static StatusResult parse_current_data(const std::vector<uint8_t>& data);
    static StatusResult parse_velocity_data(const std::vector<uint8_t>& data);
    static StatusResult parse_can_timeout_data(const std::vector<uint8_t>& data);
    static StatusResult parse_brake_data(const std::vector<uint8_t>& data);
    static StatusResult parse_motor_param_data(const std::vector<uint8_t>& data);
    static StatusResult parse_control_param_data(ControlParam param, const std::vector<uint8_t>& data);
    static StatusResult parse_device_address_data(const std::vector<uint8_t>& data);
    static StatusResult parse_advanced_param_data(AdvancedParam param, const std::vector<uint8_t>& data);
    static StatusResult parse_status_data(const std::vector<uint8_t>& data);
    static StatusResult parse_fast_state_data(const std::vector<uint8_t>& data);
    static StatusResult parse_position_data(const std::vector<uint8_t>& data);
    static StatusResult parse_mit_limits_data(const std::vector<uint8_t>& data);
    static StatusResult parse_mit_state_data(const Motor& motor, const std::vector<uint8_t>& data);

private:
    static uint16_t read_uint16_le(const std::vector<uint8_t>& data, size_t offset);
    static uint32_t read_uint32_le(const std::vector<uint8_t>& data, size_t offset);
    static int16_t read_int16_le(const std::vector<uint8_t>& data, size_t offset);
    static int32_t read_int32_le(const std::vector<uint8_t>& data, size_t offset);
    static float read_float_le(const std::vector<uint8_t>& data, size_t offset);
    static double uint_to_double(uint16_t value, double min, double max, int bits);
};

}  // namespace openarm::hexmovr_motor
