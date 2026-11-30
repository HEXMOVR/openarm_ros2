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
#include <memory>
#include <openarm/can/socket/openarm.hpp>
#include <vector>

namespace openarm_hardware {

struct MotorStateSample {
  double position = 0.0;
  double velocity = 0.0;
  double effort = 0.0;
  bool valid = false;
  uint8_t fault_code = 0;
};

struct MotorCommandSample {
  double kp = 0.0;
  double kd = 0.0;
  double position = 0.0;
  double velocity = 0.0;
  double effort = 0.0;
};

class MotorBackend {
 public:
  virtual ~MotorBackend() = default;

  virtual const char* name() const = 0;
  virtual void initialize(openarm::can::socket::OpenArm& openarm,
                          bool hand) = 0;
  virtual void configure(openarm::can::socket::OpenArm& openarm) = 0;
  virtual void activate(openarm::can::socket::OpenArm& openarm) = 0;
  virtual void deactivate(openarm::can::socket::OpenArm& openarm) = 0;
  virtual void read(openarm::can::socket::OpenArm& openarm, bool hand,
                    std::vector<MotorStateSample>& states) = 0;
  virtual void write(openarm::can::socket::OpenArm& openarm,
                     const std::vector<MotorCommandSample>& commands) = 0;
};

std::unique_ptr<MotorBackend> make_damiao_backend();

std::unique_ptr<MotorBackend> make_hexmovr_backend(
    const std::vector<uint32_t>& arm_send_can_ids,
    const std::vector<uint32_t>& arm_recv_can_ids, uint32_t gripper_send_can_id,
    uint32_t gripper_recv_can_id);

}  // namespace openarm_hardware
