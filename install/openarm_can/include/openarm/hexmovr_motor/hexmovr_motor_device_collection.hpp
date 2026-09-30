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

#include <memory>
#include <vector>

#include "../canbus/can_device_collection.hpp"
#include "../canbus/can_socket.hpp"
#include "hexmovr_motor_device.hpp"

namespace openarm::hexmovr_motor {

class HexmovrDeviceCollection {
public:
    explicit HexmovrDeviceCollection(canbus::CANSocket& can_socket);
    virtual ~HexmovrDeviceCollection() = default;

    void init_motor_devices(const std::vector<uint32_t>& send_can_ids,
                            const std::vector<uint32_t>& recv_can_ids,
                            const std::vector<MITLimits>& mit_limits = {});

    void clear_error_one(int i);
    void clear_error_all();
    void free_one(int i);
    void free_all();
    void set_zero(int i);
    void set_zero_all();
    void read_current_one(int i);
    void read_current_all();
    void read_velocity_one(int i);
    void read_velocity_all();
    void read_position_one(int i);
    void read_position_all();
    void read_version_one(int i);
    void read_version_all();
    void read_motor_param_one(int i);
    void read_motor_param_all();
    void read_control_param_one(int i, ControlParam param);
    void read_control_param_all(ControlParam param);
    void read_all_control_params_one(int i);
    void read_all_control_params_all();
    void write_control_param_one(int i, ControlParam param, double value);
    void write_control_param_all(ControlParam param, const std::vector<double>& values);
    void read_device_address_one(int i);
    void read_device_address_all();
    void write_device_address_one(int i, uint8_t device_address);
    void read_mit_limits_one(int i);
    void read_mit_limits_all();
    void write_mit_limits_one(int i, const MITLimits& limits);
    void write_mit_limits_all(const std::vector<MITLimits>& limits);
    void read_mit_state_one(int i);
    void read_mit_state_all();
    void read_advanced_param_one(int i, AdvancedParam param);
    void read_advanced_param_all(AdvancedParam param);
    void read_all_advanced_params_one(int i);
    void read_all_advanced_params_all();
    void write_advanced_param_one(int i, AdvancedParam param, double value);
    void write_advanced_param_all(AdvancedParam param, const std::vector<double>& values);
    void read_status_one(int i);
    void read_status_all();
    void read_fast_state_one(int i);
    void read_fast_state_all();
    void read_can_timeout_one(int i);
    void read_can_timeout_all();
    void write_can_timeout_one(int i, const CANTimeoutParam& timeout_param);
    void write_can_timeout_all(const std::vector<CANTimeoutParam>& timeout_params);
    void brake_control_one(int i, BrakeCommand command);
    void brake_control_all(BrakeCommand command);
    void read_brake_state_one(int i);
    void read_brake_state_all();

    void current_control_one(int i, double current_a);
    void current_control_all(const std::vector<double>& currents_a);
    void velocity_control_one(int i, double velocity_rad_s);
    void velocity_control_all(const std::vector<double>& velocities_rad_s);
    void absolute_position_control_one(int i, double position_rad);
    void absolute_position_control_all(const std::vector<double>& positions_rad);
    void relative_position_control_one(int i, double position_rad);
    void relative_position_control_all(const std::vector<double>& positions_rad);
    void trapezoid_position_control_one(int i, PositionType type, double position_rad);
    void position_filter_control_one(int i, PositionType type, double position_rad);
    void mit_control_one(int i, const MITParam& mit_param);
    void mit_control_all(const std::vector<MITParam>& mit_params);

    std::vector<Motor> get_motors() const;
    Motor get_motor(int i) const;
    canbus::CANDeviceCollection& get_device_collection() { return *device_collection_; }

protected:
    void send_command_to_device(std::shared_ptr<HexmovrCANDevice> device, const CANPacket& packet);

    canbus::CANSocket& can_socket_;
    std::vector<Motor> motors_;
    std::vector<std::shared_ptr<HexmovrCANDevice>> devices_;
    std::unique_ptr<canbus::CANDeviceCollection> device_collection_;
};

}  // namespace openarm::hexmovr_motor
