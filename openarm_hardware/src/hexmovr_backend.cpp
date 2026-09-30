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

#include "openarm_hardware/motor_backend.hpp"

#include <chrono>
#include <thread>

#include <openarm/hexmovr_motor/hexmovr_motor_control.hpp>

namespace openarm_hardware {
namespace {

class HexmovrBackend : public MotorBackend {
 public:
  HexmovrBackend(const std::vector<uint32_t>& arm_send_can_ids,
                 const std::vector<uint32_t>& arm_recv_can_ids,
                 uint32_t gripper_send_can_id,
                 uint32_t gripper_recv_can_id)
      : arm_send_can_ids_(arm_send_can_ids),
        arm_recv_can_ids_(arm_recv_can_ids),
        gripper_send_can_id_(gripper_send_can_id),
        gripper_recv_can_id_(gripper_recv_can_id) {}

  const char* name() const override { return "hexmovr"; }

  void initialize(openarm::can::socket::OpenArm& openarm, bool hand) override {
    std::vector<uint32_t> send_can_ids = arm_send_can_ids_;
    std::vector<uint32_t> recv_can_ids = arm_recv_can_ids_;
    if (hand) {
      send_can_ids.push_back(gripper_send_can_id_);
      recv_can_ids.push_back(gripper_recv_can_id_);
    }
    openarm.init_hexmovr_motors(send_can_ids, recv_can_ids);
  }

  void configure(openarm::can::socket::OpenArm& openarm) override {
    auto& hexmovr = openarm.get_hexmovr();
    hexmovr.clear_error_all();
    hexmovr.read_status_all();
    hexmovr.read_position_all();
    hexmovr.read_fast_state_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    openarm.recv_all();
  }

  void activate(openarm::can::socket::OpenArm& openarm) override {
    auto& hexmovr = openarm.get_hexmovr();
    hexmovr.clear_error_all();
    hexmovr.read_mit_limits_all();
    hexmovr.read_position_all();
    hexmovr.read_fast_state_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    openarm.recv_all(10000);
  }

  void deactivate(openarm::can::socket::OpenArm& openarm) override {
    for (int i = 0; i < 3; ++i) {
      openarm.get_hexmovr().free_all();
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      openarm.recv_all();
    }
  }

  void read(openarm::can::socket::OpenArm& openarm, bool hand,
            std::vector<MotorStateSample>& states) override {
    auto& hexmovr = openarm.get_hexmovr();
    hexmovr.read_position_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    openarm.recv_all(10000);

    const auto& position_motors = hexmovr.get_motors();
    std::vector<double> raw_multi_turn_positions(position_motors.size(), 0.0);
    for (size_t i = 0; i < position_motors.size(); ++i) {
      raw_multi_turn_positions[i] = position_motors[i].get_position();
    }

    hexmovr.read_fast_state_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    openarm.recv_all(10000);

    const auto& motors = hexmovr.get_motors();
    states.resize(kArmDof + (hand ? 1 : 0));
    for (size_t i = 0; i < states.size() && i < motors.size(); ++i) {
      states[i].position =
          i < raw_multi_turn_positions.size() ? raw_multi_turn_positions[i]
                                              : motors[i].get_position();
      states[i].velocity = motors[i].get_velocity();
      states[i].effort = motors[i].get_torque();
    }
  }

  void write(openarm::can::socket::OpenArm& openarm,
             const std::vector<MotorCommandSample>& commands) override {
    std::vector<openarm::hexmovr_motor::MITParam> params;
    for (const auto& command : commands) {
      params.push_back({command.kp, command.kd, command.position,
                        command.velocity, command.effort});
    }
    openarm.get_hexmovr().mit_control_all(params);
  }

 private:
  static constexpr size_t kArmDof = 7;
  std::vector<uint32_t> arm_send_can_ids_;
  std::vector<uint32_t> arm_recv_can_ids_;
  uint32_t gripper_send_can_id_;
  uint32_t gripper_recv_can_id_;
};

}  // namespace

std::unique_ptr<MotorBackend> make_hexmovr_backend(
    const std::vector<uint32_t>& arm_send_can_ids,
    const std::vector<uint32_t>& arm_recv_can_ids,
    uint32_t gripper_send_can_id,
    uint32_t gripper_recv_can_id) {
  return std::make_unique<HexmovrBackend>(
      arm_send_can_ids, arm_recv_can_ids, gripper_send_can_id,
      gripper_recv_can_id);
}

}  // namespace openarm_hardware
