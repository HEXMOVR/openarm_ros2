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

#include "../canbus/can_device.hpp"
#include "hexmovr_motor.hpp"
#include "hexmovr_motor_control.hpp"

namespace openarm::hexmovr_motor {

class HexmovrCANDevice : public canbus::CANDevice {
public:
    explicit HexmovrCANDevice(Motor& motor, canid_t recv_can_mask, bool use_fd = false);

    void callback(const can_frame& frame) override;
    void callback(const canfd_frame& frame) override;

    can_frame create_can_frame(canid_t send_can_id, const std::vector<uint8_t>& data);
    canfd_frame create_canfd_frame(canid_t send_can_id, const std::vector<uint8_t>& data);

    Motor& get_motor() { return motor_; }

private:
    std::vector<uint8_t> get_data_from_frame(const can_frame& frame);
    std::vector<uint8_t> get_data_from_frame(const canfd_frame& frame);

    Motor& motor_;
    bool use_fd_;
};

}  // namespace openarm::hexmovr_motor
