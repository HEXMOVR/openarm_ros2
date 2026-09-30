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

#include "hexmovr_motor_constants.hpp"

namespace openarm::hexmovr_motor {

struct MotorState {
    double position_rad = 0.0;
    double velocity_rad_s = 0.0;
    double torque_nm = 0.0;
    double q_current_a = 0.0;
    double bus_voltage_v = 0.0;
    double bus_current_a = 0.0;
    int temperature_c = 0;
    RunMode run_mode = RunMode::OFF;
    uint8_t fault_code = 0;
    bool can_timeout_enabled = false;
    uint16_t can_timeout_ms = 0;
    uint8_t can_timeout_action_flags = 0;
    BrakeState brake_state = BrakeState::UNKNOWN;
    uint16_t boot_version = 0;
    uint16_t software_version = 0;
    uint16_t hardware_version = 0;
    uint8_t can_protocol_version = 0;
    double torque_constant_nm_per_a = 0.0;
    double position_max_speed_rad_s = 0.0;
    double max_q_current_a = 0.0;
    double current_slope_a_s = 0.0;
    double velocity_acceleration_rad_s2 = 0.0;
    double position_kp = 0.0;
    double position_ki = 0.0;
    double velocity_kp = 0.0;
    double velocity_ki = 0.0;
    double trapezoid_acceleration_rad_s2 = 0.0;
    double trapezoid_deceleration_rad_s2 = 0.0;
    uint16_t position_filter_bandwidth_hz = 0;
    double position_filter_inertia_nm_per_turn_s2 = 0.0;
    double position_filter_feedforward_current_a = 0.0;
    uint8_t configured_device_address = 0;
    bool in_mit_mode = false;
    bool valid = false;
};

class Motor {
public:
    Motor(uint32_t send_can_id, uint32_t recv_can_id, MITLimits mit_limits = {});

    uint32_t get_send_can_id() const { return send_can_id_; }
    uint32_t get_recv_can_id() const { return recv_can_id_; }
    const MITLimits& get_mit_limits() const { return mit_limits_; }
    const MotorState& get_state() const { return state_; }

    double get_position() const { return state_.position_rad; }
    double get_velocity() const { return state_.velocity_rad_s; }
    double get_torque() const { return state_.torque_nm; }
    uint8_t get_fault_code() const { return state_.fault_code; }

    void set_mit_limits(const MITLimits& limits);

protected:
    friend class HexmovrCANDevice;
    friend class CanPacketDecoder;

    void update_state(const MotorState& state);

    uint32_t send_can_id_;
    uint32_t recv_can_id_;
    MITLimits mit_limits_;
    MotorState state_;
};

}  // namespace openarm::hexmovr_motor
