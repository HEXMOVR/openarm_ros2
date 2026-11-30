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

#include <algorithm>
#include <chrono>
#include <openarm/hexmovr_motor/hexmovr_motor_control.hpp>
#include <thread>

#include "openarm_hardware/motor_backend.hpp"

namespace openarm_hardware {
namespace {

// HexMovr replies are not guaranteed to be back-to-back on the CAN bus.  The
// generic OpenArm receiver stops as soon as the bus is momentarily idle after
// the first frame, so drain a few short windows to collect late replies (in
// particular the gripper, which is queried last).
void receive_hexmovr_replies(openarm::can::socket::OpenArm& openarm) {
  constexpr int kDrainPasses = 4;
  constexpr int kFirstTimeoutUs = 10000;
  constexpr int kNextTimeoutUs = 1000;
  for (int pass = 0; pass < kDrainPasses; ++pass) {
    openarm.recv_all(pass == 0 ? kFirstTimeoutUs : kNextTimeoutUs);
    if (pass + 1 < kDrainPasses) {
      std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
  }
}

class HexmovrBackend : public MotorBackend {
 public:
  HexmovrBackend(const std::vector<uint32_t>& arm_send_can_ids,
                 const std::vector<uint32_t>& arm_recv_can_ids,
                 uint32_t gripper_send_can_id, uint32_t gripper_recv_can_id)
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
    status_valid_.assign(send_can_ids.size(), false);
    fault_codes_.assign(send_can_ids.size(), 0);
    position_seeded_ = false;
    read_cycle_ = 0;
  }

  void configure(openarm::can::socket::OpenArm& openarm) override {
    auto& hexmovr = openarm.get_hexmovr();
    hexmovr.clear_error_all();
    hexmovr.read_status_all();
    hexmovr.read_position_all();
    hexmovr.read_fast_state_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    receive_hexmovr_replies(openarm);
  }

  void activate(openarm::can::socket::OpenArm& openarm) override {
    auto& hexmovr = openarm.get_hexmovr();
    hexmovr.clear_error_all();
    hexmovr.read_mit_limits_all();
    hexmovr.read_position_all();
    hexmovr.read_fast_state_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    receive_hexmovr_replies(openarm);
    position_seeded_ = false;
    read_cycle_ = 0;
    std::fill(status_valid_.begin(), status_valid_.end(), false);
    std::fill(fault_codes_.begin(), fault_codes_.end(), 0);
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
    // A fast-state reply contains the current position and velocity in one
    // frame.  The old path queried position, status, and fast-state on every
    // cycle, which took about 40 ms and limited joint feedback to ~23 Hz.
    // Seed the multi-turn position once, then use fast-state on each cycle;
    // OpenArmHW unwraps the single-turn position against the previous sample.
    hexmovr.invalidate_states();
    const bool seed_position = !position_seeded_;
    std::vector<double> seeded_positions;
    std::vector<bool> seeded_position_valid;
    if (seed_position) {
      hexmovr.read_position_all();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      receive_hexmovr_replies(openarm);
      const auto position_motors = hexmovr.get_motors();
      seeded_positions.resize(position_motors.size(), 0.0);
      seeded_position_valid.resize(position_motors.size(), false);
      for (size_t i = 0; i < position_motors.size(); ++i) {
        seeded_positions[i] = position_motors[i].get_position();
        seeded_position_valid[i] = position_motors[i].get_state().valid;
      }
      hexmovr.invalidate_states();
    }
    hexmovr.read_fast_state_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    receive_hexmovr_replies(openarm);
    const auto fast_motors = hexmovr.get_motors();

    // Fault/status polling is deliberately decimated.  It is not part of the
    // motion sample and polling it every cycle was the main source of the
    // low feedback rate.  A 10-cycle interval still detects a fault within
    // roughly 100–150 ms at the current controller/feedback rate.
    const bool poll_status = read_cycle_ == 0 || (read_cycle_ % 10 == 0);
    if (poll_status) {
      hexmovr.invalidate_states();
      hexmovr.read_status_all();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      receive_hexmovr_replies(openarm);
      const auto status_motors = hexmovr.get_motors();
      for (size_t i = 0; i < status_valid_.size() && i < status_motors.size();
           ++i) {
        // Keep the last known-good status across a missed decimated poll;
        // the fast-state response remains the per-cycle freshness check.
        if (status_motors[i].get_state().valid) {
          status_valid_[i] = true;
          fault_codes_[i] = status_motors[i].get_fault_code();
        }
      }
    }

    states.resize(kArmDof + (hand ? 1 : 0));
    for (size_t i = 0; i < states.size() && i < fast_motors.size(); ++i) {
      // The first position response is multi-turn and must seed the joint
      // unwrap.  Fast-state position is single-turn; using it for the first
      // sample can change a valid angle by +/-2*pi and cause a large startup
      // motion in the mirror controller.
      states[i].position = seed_position && i < seeded_positions.size() &&
                                   seeded_position_valid[i]
                               ? seeded_positions[i]
                               : fast_motors[i].get_position();
      states[i].velocity = fast_motors[i].get_velocity();
      states[i].effort = fast_motors[i].get_torque();
      // Real-time feedback completeness is determined by the fast-state
      // response (and the one-time multi-turn position seed).  Status polling
      // is deliberately decimated and may miss an individual reply without
      // meaning that position/velocity feedback is lost.  Gating validity on
      // status_valid_ made one dropped status frame look like a missing motor
      // and caused OpenArmHW to stop after only three cycles.
      states[i].valid = fast_motors[i].get_state().valid &&
                        (!seed_position || (i < seeded_position_valid.size() &&
                                            seeded_position_valid[i]));
      states[i].fault_code = i < fault_codes_.size() ? fault_codes_[i] : 0;
    }
    position_seeded_ = true;
    ++read_cycle_;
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
  bool position_seeded_{false};
  uint64_t read_cycle_{0};
  std::vector<bool> status_valid_;
  std::vector<uint8_t> fault_codes_;
};

}  // namespace

std::unique_ptr<MotorBackend> make_hexmovr_backend(
    const std::vector<uint32_t>& arm_send_can_ids,
    const std::vector<uint32_t>& arm_recv_can_ids, uint32_t gripper_send_can_id,
    uint32_t gripper_recv_can_id) {
  return std::make_unique<HexmovrBackend>(arm_send_can_ids, arm_recv_can_ids,
                                          gripper_send_can_id,
                                          gripper_recv_can_id);
}

}  // namespace openarm_hardware
