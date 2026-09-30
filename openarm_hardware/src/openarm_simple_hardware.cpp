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

#include "openarm_hardware/openarm_simple_hardware.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/rclcpp.hpp"

namespace openarm_hardware {

OpenArmHW::OpenArmHW() = default;

bool OpenArmHW::parse_config(const hardware_interface::HardwareInfo& info) {
  // Parse CAN interface (default: can0)
  auto it = info.hardware_parameters.find("can_interface");
  can_interface_ = (it != info.hardware_parameters.end()) ? it->second : "can0";

  // Parse motor protocol (default: hexmovr)
  it = info.hardware_parameters.find("motor_protocol");
  std::string motor_protocol =
      (it != info.hardware_parameters.end()) ? it->second : "hexmovr";
  std::transform(motor_protocol.begin(), motor_protocol.end(),
                 motor_protocol.begin(), ::tolower);
  if (motor_protocol == "damiao") {
    motor_protocol_ = MotorProtocol::Damiao;
  } else if (motor_protocol == "hexmovr") {
    motor_protocol_ = MotorProtocol::Hexmovr;
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                 "Unsupported motor_protocol='%s'. Expected 'damiao' or "
                 "'hexmovr'.",
                 motor_protocol.c_str());
    return false;
  }

  if (motor_protocol_ == MotorProtocol::Hexmovr) {
    kp_ = DEFAULT_HEXMOVR_KP;
    kd_ = DEFAULT_HEXMOVR_KD;
  } else {
    kp_ = DEFAULT_DAMIAO_KP;
    kd_ = DEFAULT_DAMIAO_KD;
  }

  // Parse arm prefix (default: empty for single arm, "left_" or "right_" for
  // bimanual)
  it = info.hardware_parameters.find("arm_prefix");
  arm_prefix_ = (it != info.hardware_parameters.end()) ? it->second : "";

  // Parse gripper enable (default: true for V10)
  it = info.hardware_parameters.find("hand");
  if (it == info.hardware_parameters.end()) {
    hand_ = true;  // Default to true for V10
  } else {
    // Handle both "true"/"True" and "false"/"False"
    std::string value = it->second;
    std::transform(value.begin(), value.end(), value.begin(), ::tolower);
    hand_ = (value == "true");
  }

  // Parse CAN-FD enable. Damiao uses CAN-FD by default; HexMovr uses standard
  // CAN by default.
  it = info.hardware_parameters.find("can_fd");
  if (it == info.hardware_parameters.end()) {
    can_fd_ = (motor_protocol_ == MotorProtocol::Damiao);
  } else {
    // Handle both "true"/"True" and "false"/"False"
    std::string value = it->second;
    std::transform(value.begin(), value.end(), value.begin(), ::tolower);
    can_fd_ = (value == "true");
  }

  if (motor_protocol_ == MotorProtocol::Hexmovr && can_fd_) {
    RCLCPP_WARN(rclcpp::get_logger("OpenArmHW"),
                "HexMovr uses standard CAN. Overriding can_fd=true to false.");
    can_fd_ = false;
  }

  // Parse activation behavior
  it = info.hardware_parameters.find("return_to_zero_on_activate");
  if (it != info.hardware_parameters.end()) {
    std::string value = it->second;
    std::transform(value.begin(), value.end(), value.begin(), ::tolower);
    return_to_zero_on_activate_ = (value == "true");
  } else {
    // Conservative default for HexMovr: do not move on activation.
    return_to_zero_on_activate_ = (motor_protocol_ == MotorProtocol::Damiao);
  }

  // Parse motor output enable. For HexMovr default to observation-only until
  // joint directions/zeroes are validated.
  it = info.hardware_parameters.find("enable_motor_output");
  if (it != info.hardware_parameters.end()) {
    std::string value = it->second;
    std::transform(value.begin(), value.end(), value.begin(), ::tolower);
    enable_motor_output_ = (value == "true");
  } else {
    enable_motor_output_ = (motor_protocol_ == MotorProtocol::Damiao);
  }

  // Parse HexMovr CAN IDs
  if (motor_protocol_ == MotorProtocol::Hexmovr) {
    for (size_t i = 1; i <= ARM_DOF; ++i) {
      it = info.hardware_parameters.find("joint" + std::to_string(i) +
                                         "_send_can_id");
      if (it != info.hardware_parameters.end() && !it->second.empty()) {
        hexmovr_send_can_ids_[i - 1] =
            static_cast<uint32_t>(std::stoul(it->second, nullptr, 0));
      }
      it = info.hardware_parameters.find("joint" + std::to_string(i) +
                                         "_recv_can_id");
      if (it != info.hardware_parameters.end() && !it->second.empty()) {
        hexmovr_recv_can_ids_[i - 1] =
            static_cast<uint32_t>(std::stoul(it->second, nullptr, 0));
      }
    }
    it = info.hardware_parameters.find("gripper_send_can_id");
    if (it != info.hardware_parameters.end() && !it->second.empty()) {
      hexmovr_gripper_send_can_id_ =
          static_cast<uint32_t>(std::stoul(it->second, nullptr, 0));
    }
    it = info.hardware_parameters.find("gripper_recv_can_id");
    if (it != info.hardware_parameters.end() && !it->second.empty()) {
      hexmovr_gripper_recv_can_id_ =
          static_cast<uint32_t>(std::stoul(it->second, nullptr, 0));
    }
  }

  // Parse per-joint motor output enable flags.
  for (size_t i = 1; i <= ARM_DOF; ++i) {
    it = info.hardware_parameters.find("joint" + std::to_string(i) +
                                       "_enable_output");
    if (it != info.hardware_parameters.end() && !it->second.empty()) {
      std::string value = it->second;
      std::transform(value.begin(), value.end(), value.begin(), ::tolower);
      joint_output_enabled_[i - 1] = (value == "true");
    }
  }

  // Parse control gains
  for (size_t i = 1; i <= ARM_DOF; ++i) {
    it = info.hardware_parameters.find("kp" + std::to_string(i));
    if (it != info.hardware_parameters.end()) {
      kp_[i - 1] = std::stod(it->second);
    }
    it = info.hardware_parameters.find("kd" + std::to_string(i));
    if (it != info.hardware_parameters.end()) {
      kd_[i - 1] = std::stod(it->second);
    }
  }
  // Parse ee_type (default: parallel_link for v10)
  it = info.hardware_parameters.find("ee_type");
  ee_type_ =
      (it != info.hardware_parameters.end()) ? it->second : "parallel_link";
  if (hand_) {
    it = info.hardware_parameters.find("kp_hand");
    if (it != info.hardware_parameters.end()) {
      gripper_kp_ = std::stod(it->second);
    }
    it = info.hardware_parameters.find("kd_hand");
    if (it != info.hardware_parameters.end()) {
      gripper_kd_ = std::stod(it->second);
    }
  }

  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
              "Configuration: CAN=%s, protocol=%s, arm_prefix=%s, hand=%s, "
              "can_fd=%s, return_to_zero_on_activate=%s, enable_motor_output=%s",
              can_interface_.c_str(), motor_protocol_name(), arm_prefix_.c_str(),
              hand_ ? "enabled" : "disabled", can_fd_ ? "enabled" : "disabled",
              return_to_zero_on_activate_ ? "true" : "false",
              enable_motor_output_ ? "true" : "false");
  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
              "MIT gains: kp=[%.2f %.2f %.2f %.2f %.2f %.2f %.2f], "
              "kd=[%.2f %.2f %.2f %.2f %.2f %.2f %.2f]",
              kp_[0], kp_[1], kp_[2], kp_[3], kp_[4], kp_[5], kp_[6], kd_[0],
              kd_[1], kd_[2], kd_[3], kd_[4], kd_[5], kd_[6]);
  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
              "Joint output enable: [%s %s %s %s %s %s %s]",
              joint_output_enabled_[0] ? "on" : "off",
              joint_output_enabled_[1] ? "on" : "off",
              joint_output_enabled_[2] ? "on" : "off",
              joint_output_enabled_[3] ? "on" : "off",
              joint_output_enabled_[4] ? "on" : "off",
              joint_output_enabled_[5] ? "on" : "off",
              joint_output_enabled_[6] ? "on" : "off");
  if (motor_protocol_ == MotorProtocol::Hexmovr) {
    RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
                "HexMovr CAN IDs: send=[0x%X 0x%X 0x%X 0x%X 0x%X 0x%X "
                "0x%X], recv=[0x%X 0x%X 0x%X 0x%X 0x%X 0x%X 0x%X]",
                hexmovr_send_can_ids_[0], hexmovr_send_can_ids_[1],
                hexmovr_send_can_ids_[2], hexmovr_send_can_ids_[3],
                hexmovr_send_can_ids_[4], hexmovr_send_can_ids_[5],
                hexmovr_send_can_ids_[6], hexmovr_recv_can_ids_[0],
                hexmovr_recv_can_ids_[1], hexmovr_recv_can_ids_[2],
                hexmovr_recv_can_ids_[3], hexmovr_recv_can_ids_[4],
                hexmovr_recv_can_ids_[5], hexmovr_recv_can_ids_[6]);
    if (hand_) {
      RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
                  "HexMovr gripper CAN IDs: send=0x%X, recv=0x%X",
                  hexmovr_gripper_send_can_id_, hexmovr_gripper_recv_can_id_);
    }
  }
  return true;
}

void OpenArmHW::generate_joint_names() {
  joint_names_.clear();
  // TODO: read from urdf properly and sort in the future.
  // Currently, the joint names are hardcoded for order consistency to align
  // with hardware. Generate arm joint names: openarm_{arm_prefix}joint{N}
  for (size_t i = 1; i <= ARM_DOF; ++i) {
    std::string joint_name =
        "openarm_" + arm_prefix_ + "joint" + std::to_string(i);
    joint_names_.push_back(joint_name);
  }

  // Generate gripper joint name if enabled
  if (hand_) {
    std::string gripper_joint_name = "openarm_" + arm_prefix_ + "finger_joint1";
    joint_names_.push_back(gripper_joint_name);
    RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"), "Added gripper joint: %s",
                gripper_joint_name.c_str());
  } else {
    RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
                "Gripper joint NOT added because hand_=false");
  }

  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
              "Generated %zu joint names for arm prefix '%s'",
              joint_names_.size(), arm_prefix_.c_str());
}

hardware_interface::CallbackReturn OpenArmHW::on_init(
    const hardware_interface::HardwareInfo& info) {
  if (hardware_interface::SystemInterface::on_init(info) !=
      CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  // Parse configuration
  if (!parse_config(info)) {
    return CallbackReturn::ERROR;
  }

  // Generate joint names based on arm prefix
  generate_joint_names();

  // Validate joint count (7 arm joints + optional gripper)
  size_t expected_joints = ARM_DOF + (hand_ ? 1 : 0);
  if (joint_names_.size() != expected_joints) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                 "Generated %zu joint names, expected %zu", joint_names_.size(),
                 expected_joints);
    return CallbackReturn::ERROR;
  }

  // Initialize OpenArm with configurable CAN-FD setting
  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
              "Initializing OpenArm on %s with CAN-FD %s...",
              can_interface_.c_str(), can_fd_ ? "enabled" : "disabled");
  openarm_ =
      std::make_unique<openarm::can::socket::OpenArm>(can_interface_, can_fd_);

  if (motor_protocol_ == MotorProtocol::Damiao) {
    motor_backend_ = make_damiao_backend();
  } else {
    motor_backend_ = make_hexmovr_backend(
        hexmovr_send_can_ids_, hexmovr_recv_can_ids_,
        hexmovr_gripper_send_can_id_, hexmovr_gripper_recv_can_id_);
  }
  motor_backend_->initialize(*openarm_, hand_);

  // Initialize state and command vectors based on generated joint count
  const size_t total_joints = joint_names_.size();
  pos_commands_.resize(total_joints, 0.0);
  vel_commands_.resize(total_joints, 0.0);
  tau_commands_.resize(total_joints, 0.0);
  pos_states_.resize(total_joints, 0.0);
  vel_states_.resize(total_joints, 0.0);
  tau_states_.resize(total_joints, 0.0);

  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
              "OpenArm V10 Simple HW initialized successfully");

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OpenArmHW::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  motor_backend_->configure(*openarm_);

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
OpenArmHW::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        joint_names_[i], hardware_interface::HW_IF_POSITION, &pos_states_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        joint_names_[i], hardware_interface::HW_IF_VELOCITY, &vel_states_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        joint_names_[i], hardware_interface::HW_IF_EFFORT, &tau_states_[i]));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
OpenArmHW::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  // TODO: consider exposing only needed interfaces to avoid undefined behavior.
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
        joint_names_[i], hardware_interface::HW_IF_POSITION,
        &pos_commands_[i]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
        joint_names_[i], hardware_interface::HW_IF_VELOCITY,
        &vel_commands_[i]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
        joint_names_[i], hardware_interface::HW_IF_EFFORT, &tau_commands_[i]));
  }

  return command_interfaces;
}

hardware_interface::CallbackReturn OpenArmHW::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"), "Activating OpenArm V10...");
  motor_backend_->activate(*openarm_);

  if (return_to_zero_on_activate_) {
    return_to_zero();
  } else {
    RCLCPP_WARN(rclcpp::get_logger("OpenArmHW"),
                "Skipping automatic return_to_zero() on activation.");
  }

  // Prevent a startup jump: initialize commanded positions to the current state
  // before ros2_control begins sending position commands.
  read(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration::from_seconds(0.0));
  for (size_t i = 0;
       i < ARM_DOF && i < pos_commands_.size() && i < pos_states_.size();
       ++i) {
    pos_commands_[i] = pos_states_[i];
    vel_commands_[i] = 0.0;
    tau_commands_[i] = 0.0;
  }
  if (hand_ && joint_names_.size() > ARM_DOF && pos_commands_.size() > ARM_DOF &&
      pos_states_.size() > ARM_DOF) {
    pos_commands_[ARM_DOF] = pos_states_[ARM_DOF];
    vel_commands_[ARM_DOF] = 0.0;
    tau_commands_[ARM_DOF] = 0.0;
    gripper_command_initialized_ = false;
    gripper_startup_hold_active_ = false;
    gripper_valid_samples_ = 0;
  }
  commands_initialized_ = true;

  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"), "OpenArm V10 activated");
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OpenArmHW::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"), "Deactivating OpenArm V10...");

  motor_backend_->deactivate(*openarm_);

  commands_initialized_ = false;
  gripper_command_initialized_ = false;
  gripper_startup_hold_active_ = false;
  gripper_valid_samples_ = 0;
  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"), "OpenArm V10 deactivated");
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type OpenArmHW::read(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  std::vector<MotorStateSample> motor_states;
  motor_backend_->read(*openarm_, hand_, motor_states);

  for (size_t i = 0; i < ARM_DOF && i < motor_states.size(); ++i) {
    pos_states_[i] = motor_states[i].position;
    vel_states_[i] = motor_states[i].velocity;
    tau_states_[i] = motor_states[i].effort;
  }

  // Read gripper state if enabled
  if (hand_ && joint_names_.size() > ARM_DOF && motor_states.size() > ARM_DOF) {
    const double raw_candidate = gripper_unwrap_raw_joint(
        motor_radians_to_joint(motor_states[ARM_DOF].position));
    gripper_raw_state_ = raw_candidate;
    pos_states_[ARM_DOF] = gripper_raw_state_;
    gripper_state_valid_ = true;
    ++gripper_valid_samples_;
    vel_states_[ARM_DOF] = motor_states[ARM_DOF].velocity;
    tau_states_[ARM_DOF] = motor_states[ARM_DOF].effort;
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type OpenArmHW::write(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  if (!enable_motor_output_) {
    return hardware_interface::return_type::OK;
  }

  if (!commands_initialized_) {
    for (size_t i = 0; i < pos_commands_.size() && i < pos_states_.size();
         ++i) {
      pos_commands_[i] = pos_states_[i];
      vel_commands_[i] = 0.0;
      tau_commands_[i] = 0.0;
    }
    commands_initialized_ = true;
  }

  std::vector<MotorCommandSample> commands;
  for (size_t i = 0; i < ARM_DOF; ++i) {
    if (joint_output_enabled_[i]) {
      commands.push_back({kp_[i], kd_[i], pos_commands_[i], vel_commands_[i],
                          tau_commands_[i]});
    } else {
      commands.push_back({0.0, 0.0, pos_states_[i], 0.0, 0.0});
    }
  }

  if (hand_ && joint_names_.size() > ARM_DOF) {
    if (motor_protocol_ == MotorProtocol::Hexmovr) {
      if (!gripper_command_initialized_ && gripper_state_valid_ &&
          gripper_valid_samples_ >= 5) {
        pos_commands_[ARM_DOF] = pos_states_[ARM_DOF];
        gripper_startup_raw_command_ = gripper_raw_state_;
        gripper_startup_hold_active_ = true;
        gripper_command_initialized_ = true;
      }
      if (!gripper_command_initialized_) {
        commands.push_back({0.0, 0.0, 0.0, 0.0, 0.0});
        motor_backend_->write(*openarm_, commands);
        openarm_->recv_all(1000);
        return hardware_interface::return_type::OK;
      }
    }

    double raw_joint_command = 0.0;
    if (gripper_startup_hold_active_ &&
        std::abs(pos_commands_[ARM_DOF] - pos_states_[ARM_DOF]) < 1e-3) {
      raw_joint_command = gripper_startup_raw_command_;
    } else {
      gripper_startup_hold_active_ = false;
      raw_joint_command = pos_commands_[ARM_DOF];
    }
    const double motor_command = joint_to_motor_radians(raw_joint_command);
    commands.push_back({gripper_kp_, gripper_kd_, motor_command, 0.0, 0.0});
  }

  motor_backend_->write(*openarm_, commands);
  openarm_->recv_all(1000);
  return hardware_interface::return_type::OK;
}

void OpenArmHW::return_to_zero() {
  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"), "Returning to zero position...");

  std::vector<MotorStateSample> motor_states;
  motor_backend_->read(*openarm_, hand_, motor_states);

  std::vector<double> start_pos(ARM_DOF, 0.0);
  for (size_t i = 0; i < ARM_DOF && i < motor_states.size(); ++i) {
    start_pos[i] = motor_states[i].position;
  }

  const int steps = 200;
  const int step_ms = 10;

  for (int step = 0; step <= steps; ++step) {
    double t = static_cast<double>(step) / steps;
    std::vector<MotorCommandSample> commands;
    for (size_t i = 0; i < ARM_DOF; ++i) {
      double target = start_pos[i] + t * (ZERO_POSITION[i] - start_pos[i]);
      commands.push_back({kp_[i], kd_[i], target, 0.0, 0.0});
    }
    if (hand_) {
      commands.push_back({GRIPPER_KP, GRIPPER_KD,
                          joint_to_motor_radians(GRIPPER_JOINT_0_POSITION),
                          0.0, 0.0});
    }

    motor_backend_->write(*openarm_, commands);
    openarm_->recv_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(step_ms));
  }

  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"), "Reached zero position");
}

const char* OpenArmHW::motor_protocol_name() const {
  switch (motor_protocol_) {
    case MotorProtocol::Damiao:
      return "damiao";
    case MotorProtocol::Hexmovr:
      return "hexmovr";
  }
  return "unknown";
}

double OpenArmHW::joint_to_motor_radians(double joint_value) {
  if (ee_type_ == "pinch_gripper") {
    // revolute: joint 0-1.5708 rad -> motor 0-1.5708
    return joint_value;
  } else {
    // parallel_link (prismatic): 0-0.044m -> 0 to -1.0472 rad
    return (joint_value / GRIPPER_JOINT_0_POSITION) * GRIPPER_MOTOR_1_RADIANS;
  }
}

double OpenArmHW::motor_radians_to_joint(double motor_radians) {
  if (ee_type_ == "pinch_gripper") {
    // revolute:
    return motor_radians;
  } else {
    // parallel_link (prismatic)
    return GRIPPER_JOINT_0_POSITION * (motor_radians / GRIPPER_MOTOR_1_RADIANS);
  }
}

double OpenArmHW::gripper_unwrap_raw_joint(double signed_joint_value) const {
  if (ee_type_ == "pinch_gripper") {
    return signed_joint_value;
  }
  constexpr double kTwoPi = 6.28318530717958647692;
  const double raw_period =
      std::abs(GRIPPER_JOINT_0_POSITION *
               (kTwoPi / GRIPPER_MOTOR_1_RADIANS));
  const double half_period = raw_period / 2.0;
  while (signed_joint_value > half_period) {
    signed_joint_value -= raw_period;
  }
  while (signed_joint_value < -half_period) {
    signed_joint_value += raw_period;
  }
  return signed_joint_value;
}

}  // namespace openarm_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(openarm_hardware::OpenArmHW,
                       hardware_interface::SystemInterface)
