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

#include <chrono>
#include <openarm/damiao_motor/dm_motor_constants.hpp>
#include <thread>

#include "openarm_hardware/motor_backend.hpp"

namespace openarm_hardware {
namespace {

class DamiaoBackend : public MotorBackend {
 public:
  const char* name() const override { return "damiao"; }

  void initialize(openarm::can::socket::OpenArm& openarm, bool hand) override {
    openarm.init_arm_motors(kMotorTypes, kSendCanIds, kRecvCanIds);
    if (hand) {
      openarm.init_gripper_motor(kGripperMotorType, kGripperSendCanId,
                                 kGripperRecvCanId);
    }
  }

  void configure(openarm::can::socket::OpenArm& openarm) override {
    openarm.refresh_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    openarm.recv_all();
  }

  void activate(openarm::can::socket::OpenArm& openarm) override {
    openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);
    openarm.enable_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    openarm.recv_all();
  }

  void deactivate(openarm::can::socket::OpenArm& openarm) override {
    for (int i = 0; i < 3; ++i) {
      openarm.disable_all();
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      openarm.recv_all();
    }
  }

  void read(openarm::can::socket::OpenArm& openarm, bool hand,
            std::vector<MotorStateSample>& states) override {
    openarm.refresh_all();
    openarm.recv_all();

    states.resize(kArmDof + (hand ? 1 : 0));
    const auto& arm_motors = openarm.get_arm().get_motors();
    for (size_t i = 0; i < kArmDof && i < arm_motors.size(); ++i) {
      states[i].position = arm_motors[i].get_position();
      states[i].velocity = arm_motors[i].get_velocity();
      states[i].effort = arm_motors[i].get_torque();
      states[i].valid = true;
    }

    if (hand && states.size() > kArmDof) {
      const auto& gripper_motors = openarm.get_gripper().get_motors();
      if (!gripper_motors.empty()) {
        states[kArmDof].position = gripper_motors[0].get_position();
        states[kArmDof].velocity = 0.0;
        states[kArmDof].effort = 0.0;
        states[kArmDof].valid = true;
      }
    }
  }

  void write(openarm::can::socket::OpenArm& openarm,
             const std::vector<MotorCommandSample>& commands) override {
    std::vector<openarm::damiao_motor::MITParam> arm_params;
    for (size_t i = 0; i < kArmDof && i < commands.size(); ++i) {
      arm_params.push_back({commands[i].kp, commands[i].kd,
                            commands[i].position, commands[i].velocity,
                            commands[i].effort});
    }
    openarm.get_arm().mit_control_all(arm_params);

    if (commands.size() > kArmDof) {
      const auto& command = commands[kArmDof];
      openarm.get_gripper().mit_control_all(
          {{command.kp, command.kd, command.position, command.velocity,
            command.effort}});
    }
  }

 private:
  static constexpr size_t kArmDof = 7;
  const std::vector<openarm::damiao_motor::MotorType> kMotorTypes = {
      openarm::damiao_motor::MotorType::DM8009,
      openarm::damiao_motor::MotorType::DM8009,
      openarm::damiao_motor::MotorType::DM4340,
      openarm::damiao_motor::MotorType::DM4340,
      openarm::damiao_motor::MotorType::DM4310,
      openarm::damiao_motor::MotorType::DM4310,
      openarm::damiao_motor::MotorType::DM4310};
  const std::vector<uint32_t> kSendCanIds = {0x01, 0x02, 0x03, 0x04,
                                             0x05, 0x06, 0x07};
  const std::vector<uint32_t> kRecvCanIds = {0x11, 0x12, 0x13, 0x14,
                                             0x15, 0x16, 0x17};
  const openarm::damiao_motor::MotorType kGripperMotorType =
      openarm::damiao_motor::MotorType::DM4310;
  const uint32_t kGripperSendCanId = 0x08;
  const uint32_t kGripperRecvCanId = 0x18;
};

}  // namespace

std::unique_ptr<MotorBackend> make_damiao_backend() {
  return std::make_unique<DamiaoBackend>();
}

}  // namespace openarm_hardware
