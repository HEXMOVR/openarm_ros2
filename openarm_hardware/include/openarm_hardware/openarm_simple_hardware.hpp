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

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <openarm/can/socket/openarm.hpp>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "openarm_hardware/gravity_compensation.hpp"
#include "openarm_hardware/motor_backend.hpp"
#include "openarm_hardware/visibility_control.h"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace openarm_hardware {

/**
 * @brief Simplified OpenArm V10 Hardware Interface
 *
 * This is a simplified version that uses the OpenArm CAN API directly,
 * following the pattern from full_arm.cpp example. Much simpler than
 * the original implementation.
 */
class OpenArmHW : public hardware_interface::SystemInterface {
 public:
  OpenArmHW();

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareInfo& info) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces()
      override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces()
      override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& previous_state) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type read(const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type write(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;

  struct JointLimit {
    double lower;
    double upper;
  };

  // V10 default configuration
  static constexpr size_t ARM_DOF = 7;

 private:
  enum class MotorProtocol {
    Damiao,
    Hexmovr,
  };

  static constexpr bool ENABLE_GRIPPER = true;

  const std::vector<uint32_t> DEFAULT_HEXMOVR_SEND_CAN_IDS = {
      0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
  const std::vector<uint32_t> DEFAULT_HEXMOVR_RECV_CAN_IDS = {
      0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
  std::vector<uint32_t> hexmovr_send_can_ids_ = DEFAULT_HEXMOVR_SEND_CAN_IDS;
  std::vector<uint32_t> hexmovr_recv_can_ids_ = DEFAULT_HEXMOVR_RECV_CAN_IDS;
  const uint32_t DEFAULT_HEXMOVR_GRIPPER_SEND_CAN_ID = 0x08;
  const uint32_t DEFAULT_HEXMOVR_GRIPPER_RECV_CAN_ID = 0x08;
  uint32_t hexmovr_gripper_send_can_id_ = DEFAULT_HEXMOVR_GRIPPER_SEND_CAN_ID;
  uint32_t hexmovr_gripper_recv_can_id_ = DEFAULT_HEXMOVR_GRIPPER_RECV_CAN_ID;

  // Gains
  const std::vector<double> DEFAULT_DAMIAO_KP = {70.0, 70.0, 70.0, 60.0,
                                                 10.0, 10.0, 10.0};
  const std::vector<double> DEFAULT_DAMIAO_KD = {2.75, 2.5, 2.0, 2.0,
                                                 0.7,  0.6, 0.5};
  const std::vector<double> DEFAULT_HEXMOVR_KP = {20.0, 20.0, 18.0, 15.0,
                                                  5.0,  5.0,  5.0};
  const std::vector<double> DEFAULT_HEXMOVR_KD = {1.0, 0.9,  0.8, 0.7,
                                                  0.3, 0.25, 0.2};

  std::vector<double> kp_ = DEFAULT_HEXMOVR_KP;
  std::vector<double> kd_ = DEFAULT_HEXMOVR_KD;
  std::vector<bool> joint_output_enabled_ = std::vector<bool>(ARM_DOF, true);

  const double GRIPPER_JOINT_0_POSITION = 0.044;
  const double GRIPPER_JOINT_1_POSITION = 0.0;
  const double GRIPPER_MOTOR_0_RADIANS = 0.0;
  const double GRIPPER_MOTOR_1_RADIANS = -1.0472;
  const double GRIPPER_KP = 5.0;
  const double GRIPPER_KD = 0.1;

  double gripper_kp_ = GRIPPER_KP;
  double gripper_kd_ = GRIPPER_KD;
  double gripper_raw_state_ = 0.0;
  double gripper_startup_raw_command_ = 0.0;
  bool gripper_startup_hold_active_ = false;
  bool gripper_state_valid_ = false;
  bool gripper_command_initialized_ = false;
  size_t gripper_valid_samples_ = 0;

  // Configuration
  std::string can_interface_;
  std::string arm_prefix_;
  std::string ee_type_;
  MotorProtocol motor_protocol_ = MotorProtocol::Hexmovr;
  bool hand_;
  bool can_fd_;
  bool return_to_zero_on_activate_ = false;
  bool enable_motor_output_ = false;
  bool gravity_compensation_enabled_ = false;
  bool gravity_compensation_free_mode_ = false;
  double gravity_compensation_scale_ = 0.0;
  double gravity_compensation_torque_limit_ = 0.0;
  double gravity_acceleration_ = 9.81;
  double gravity_payload_mass_ = 0.0;
  double gravity_payload_x_ = 0.0;
  double gravity_payload_y_ = 0.0;
  double gravity_payload_z_ = 0.0;
  std::array<double, ARM_DOF> gravity_joint_scales_{};
  std::array<double, ARM_DOF> gravity_joint_limits_{};
  std::string gravity_model_file_;
  std::string gravity_base_link_;
  std::string gravity_tip_link_;
  GravityCompensator gravity_compensator_;
  // Number of consecutive HexMovr read cycles allowed without a complete,
  // fresh response from every configured motor.
  uint32_t feedback_timeout_cycles_ = 3;
  uint32_t missed_feedback_cycles_ = 0;
  bool feedback_fault_latched_ = false;
  bool commands_initialized_ = false;

  // OpenArm instance
  std::unique_ptr<openarm::can::socket::OpenArm> openarm_;
  std::unique_ptr<MotorBackend> motor_backend_;

  // Generated joint names for this arm instance
  std::vector<std::string> joint_names_;

  // ROS2 control state and command vectors
  std::vector<double> pos_commands_;
  std::vector<double> vel_commands_;
  std::vector<double> tau_commands_;
  std::vector<double> pos_states_;
  std::vector<double> vel_states_;
  std::vector<double> tau_states_;

  std::array<JointLimit, ARM_DOF> arm_joint_limits_;
  std::array<double, ARM_DOF> hexmovr_raw_arm_positions_;
  std::array<bool, ARM_DOF> hexmovr_raw_arm_position_valid_;

  static constexpr std::array<double, ARM_DOF> ZERO_POSITION = {
      0.0,  // joint1
      0.0,  // joint2
      0.0,  // joint3
      0.0,  // joint4
      0.0,  // joint5
      0.0,  // joint6
      0.0,  // joint7
  };

  // Helper methods
  void return_to_zero();
  bool parse_config(const hardware_interface::HardwareInfo& info);
  bool configure_gravity_compensation();
  void generate_joint_names();
  void configure_arm_joint_limits();
  const char* motor_protocol_name() const;
  double arm_motor_to_joint_position(size_t joint_index,
                                     double motor_position) const;
  double arm_joint_to_motor_position(size_t joint_index,
                                     double joint_position) const;

  // Gripper mapping functions
  double joint_to_motor_radians(double joint_value);
  double motor_radians_to_joint(double motor_radians);
  double gripper_unwrap_raw_joint(double signed_joint_value) const;
};

}  // namespace openarm_hardware
