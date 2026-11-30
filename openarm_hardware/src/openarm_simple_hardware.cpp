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
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <sstream>
#include <thread>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/rclcpp.hpp"

namespace openarm_hardware {
namespace {

constexpr double kTwoPi = 2.0 * M_PI;
constexpr double kLimitTolerance = 1e-6;

using JointLimit = OpenArmHW::JointLimit;

constexpr std::array<JointLimit, OpenArmHW::ARM_DOF> kRightArmJointLimits = {{
    {-1.3963, 3.4907},
    {-0.17453, 3.3161},
    {-1.5708, 1.5708},
    {0.0, 2.4435},
    {-1.5708, 1.5708},
    {-0.7854, 0.7854},
    {-1.5708, 1.5708},
}};

constexpr std::array<JointLimit, OpenArmHW::ARM_DOF> kLeftArmJointLimits = {{
    {-3.4907, 1.3963},
    {-3.3161, 0.17453},
    {-1.5708, 1.5708},
    {0.0, 2.4435},
    {-1.5708, 1.5708},
    {-0.7854, 0.7854},
    {-1.5708, 1.5708},
}};

bool contains_case_insensitive(std::string value, const std::string& needle) {
  std::transform(value.begin(), value.end(), value.begin(), ::tolower);
  return value.find(needle) != std::string::npos;
}

double nearest_equivalent_to_reference(double value, double reference) {
  if (!std::isfinite(value) || !std::isfinite(reference)) {
    return value;
  }
  return value + std::round((reference - value) / kTwoPi) * kTwoPi;
}

double equivalent_inside_limit(double value, const JointLimit& limit) {
  if (!std::isfinite(value)) {
    return value;
  }
  if (value >= limit.lower - kLimitTolerance &&
      value <= limit.upper + kLimitTolerance) {
    return value;
  }

  const double min_turns = std::ceil((value - limit.upper) / kTwoPi);
  const double max_turns = std::floor((value - limit.lower) / kTwoPi);
  if (min_turns <= max_turns) {
    const double nearest_turns =
        std::clamp(std::round(value / kTwoPi), min_turns, max_turns);
    return value - nearest_turns * kTwoPi;
  }

  const double center = 0.5 * (limit.lower + limit.upper);
  return nearest_equivalent_to_reference(value, center);
}

template <size_t N>
bool parse_double_list(const std::string& text, std::array<double, N>& values) {
  std::stringstream stream(text);
  std::string token;
  size_t index = 0;
  while (std::getline(stream, token, ',')) {
    if (index >= N || token.empty()) {
      return false;
    }
    try {
      values[index] = std::stod(token);
    } catch (const std::exception&) {
      return false;
    }
    if (!std::isfinite(values[index])) {
      return false;
    }
    ++index;
  }
  if (index != N) {
    return false;
  }
  return true;
}

}  // namespace

OpenArmHW::OpenArmHW() {
  configure_arm_joint_limits();
  hexmovr_raw_arm_positions_.fill(0.0);
  hexmovr_raw_arm_position_valid_.fill(false);
  gravity_joint_scales_.fill(1.0);
  gravity_joint_limits_.fill(0.0);
}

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
  configure_arm_joint_limits();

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

  // Gravity compensation is deliberately opt-in.  The model is loaded after
  // all hardware parameters have been parsed, so a malformed enabled setup
  // fails during initialization instead of sending an unverified torque.
  auto parse_bool_parameter = [&](const char* name, bool default_value) {
    auto parameter = info.hardware_parameters.find(name);
    if (parameter == info.hardware_parameters.end()) {
      return default_value;
    }
    std::string value = parameter->second;
    std::transform(value.begin(), value.end(), value.begin(), ::tolower);
    return value == "true" || value == "1" || value == "yes";
  };
  auto parse_double_parameter = [&](const char* name, double default_value,
                                    bool& valid) {
    auto parameter = info.hardware_parameters.find(name);
    if (parameter == info.hardware_parameters.end() ||
        parameter->second.empty()) {
      return default_value;
    }
    try {
      return std::stod(parameter->second);
    } catch (const std::exception&) {
      valid = false;
      return default_value;
    }
  };
  gravity_compensation_enabled_ =
      parse_bool_parameter("gravity_compensation_enabled", false);
  gravity_compensation_free_mode_ =
      parse_bool_parameter("gravity_compensation_free_mode", false);
  bool gravity_parameters_valid = true;
  gravity_compensation_scale_ = parse_double_parameter(
      "gravity_compensation_scale", 0.0, gravity_parameters_valid);
  gravity_compensation_torque_limit_ = parse_double_parameter(
      "gravity_compensation_torque_limit_nm", 0.0, gravity_parameters_valid);
  gravity_acceleration_ = parse_double_parameter("gravity_acceleration", 9.81,
                                                 gravity_parameters_valid);
  gravity_payload_mass_ = parse_double_parameter("gravity_payload_mass_kg", 0.0,
                                                 gravity_parameters_valid);
  gravity_payload_x_ = parse_double_parameter("gravity_payload_com_x", 0.0,
                                              gravity_parameters_valid);
  gravity_payload_y_ = parse_double_parameter("gravity_payload_com_y", 0.0,
                                              gravity_parameters_valid);
  gravity_payload_z_ = parse_double_parameter("gravity_payload_com_z", 0.0,
                                              gravity_parameters_valid);
  gravity_joint_scales_.fill(1.0);
  gravity_joint_limits_.fill(gravity_compensation_torque_limit_);
  it = info.hardware_parameters.find("gravity_compensation_joint_scales");
  if (it != info.hardware_parameters.end() && !it->second.empty() &&
      !parse_double_list(it->second, gravity_joint_scales_)) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                 "gravity_compensation_joint_scales must contain seven "
                 "comma-separated finite values");
    return false;
  }
  it = info.hardware_parameters.find(
      "gravity_compensation_joint_torque_limits_nm");
  if (it != info.hardware_parameters.end() && !it->second.empty() &&
      !parse_double_list(it->second, gravity_joint_limits_)) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                 "gravity_compensation_joint_torque_limits_nm must contain "
                 "seven comma-separated finite values");
    return false;
  }
  for (size_t i = 0; i < ARM_DOF; ++i) {
    if (gravity_joint_scales_[i] < 0.0 ||
        (gravity_compensation_enabled_ && gravity_joint_limits_[i] <= 0.0)) {
      RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                   "Gravity joint scales must be non-negative and limits "
                   "must be positive");
      return false;
    }
  }
  it = info.hardware_parameters.find("gravity_model_file");
  gravity_model_file_ =
      it != info.hardware_parameters.end() ? it->second : std::string();
  it = info.hardware_parameters.find("gravity_base_link");
  gravity_base_link_ =
      it != info.hardware_parameters.end() && !it->second.empty()
          ? it->second
          : "openarm_" + arm_prefix_ + "base_link";
  it = info.hardware_parameters.find("gravity_tip_link");
  gravity_tip_link_ =
      it != info.hardware_parameters.end() && !it->second.empty()
          ? it->second
          : "openarm_" + arm_prefix_ + "ee_base_link";
  if (!gravity_parameters_valid) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                 "Invalid gravity compensation numeric parameter");
    return false;
  }

  // A single missed CAN response can be caused by scheduling or bus
  // contention.  Require a few consecutive misses before stopping the
  // ros2_control system, while still failing closed once the threshold is hit.
  it = info.hardware_parameters.find("feedback_timeout_cycles");
  if (it != info.hardware_parameters.end() && !it->second.empty()) {
    try {
      feedback_timeout_cycles_ = static_cast<uint32_t>(std::stoul(it->second));
    } catch (const std::exception&) {
      RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                   "Invalid feedback_timeout_cycles='%s'", it->second.c_str());
      return false;
    }
    if (feedback_timeout_cycles_ == 0) {
      RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                   "feedback_timeout_cycles must be greater than zero");
      return false;
    }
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

  RCLCPP_INFO(
      rclcpp::get_logger("OpenArmHW"),
      "Configuration: CAN=%s, protocol=%s, arm_prefix=%s, hand=%s, "
      "can_fd=%s, return_to_zero_on_activate=%s, enable_motor_output=%s",
      can_interface_.c_str(), motor_protocol_name(), arm_prefix_.c_str(),
      hand_ ? "enabled" : "disabled", can_fd_ ? "enabled" : "disabled",
      return_to_zero_on_activate_ ? "true" : "false",
      enable_motor_output_ ? "true" : "false");
  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
              "Gravity compensation: %s, free_mode=%s, scale=%.3f, "
              "torque_limit=%.3f Nm",
              gravity_compensation_enabled_ ? "enabled" : "disabled",
              gravity_compensation_free_mode_ ? "enabled" : "disabled",
              gravity_compensation_scale_, gravity_compensation_torque_limit_);
  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
              "Gravity joint scales: [%.2f %.2f %.2f %.2f %.2f %.2f %.2f]",
              gravity_joint_scales_[0], gravity_joint_scales_[1],
              gravity_joint_scales_[2], gravity_joint_scales_[3],
              gravity_joint_scales_[4], gravity_joint_scales_[5],
              gravity_joint_scales_[6]);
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

bool OpenArmHW::configure_gravity_compensation() {
  if (!gravity_compensation_enabled_) {
    return true;
  }
  if (motor_protocol_ != MotorProtocol::Hexmovr) {
    RCLCPP_ERROR(
        rclcpp::get_logger("OpenArmHW"),
        "Gravity compensation is currently supported only for HexMovr");
    return false;
  }
  const bool has_joint_limits = std::all_of(
      gravity_joint_limits_.begin(), gravity_joint_limits_.end(),
      [](double value) { return std::isfinite(value) && value > 0.0; });
  if (!std::isfinite(gravity_compensation_scale_) ||
      !std::isfinite(gravity_compensation_torque_limit_) ||
      gravity_compensation_scale_ <= 0.0 ||
      (!has_joint_limits && gravity_compensation_torque_limit_ <= 0.0)) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                 "Enabled gravity compensation requires positive scale and "
                 "torque limit");
    return false;
  }
  std::string error;
  if (!gravity_compensator_.configure(
          gravity_model_file_, gravity_base_link_, gravity_tip_link_,
          gravity_acceleration_, gravity_payload_mass_, gravity_payload_x_,
          gravity_payload_y_, gravity_payload_z_, error)) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                 "Gravity compensation initialization failed: %s",
                 error.c_str());
    return false;
  }
  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
              "Gravity model loaded: %s -> %s, joints=%zu",
              gravity_base_link_.c_str(), gravity_tip_link_.c_str(),
              gravity_compensator_.joint_count());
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
  if (!configure_gravity_compensation()) {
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
  missed_feedback_cycles_ = 0;
  feedback_fault_latched_ = false;
  gripper_state_valid_ = false;
  gripper_raw_state_ = 0.0;
  gripper_startup_raw_command_ = 0.0;
  motor_backend_->activate(*openarm_);

  // A disabled output arm is used as the manually dragged master in the
  // bimanual mirror demo.  Explicitly release its motors during activation;
  // merely skipping write() would leave a motor enabled by a previous run
  // holding torque until the next lifecycle transition.
  if (!enable_motor_output_) {
    motor_backend_->deactivate(*openarm_);
    RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
                "Motor output disabled; motors released for manual drag.");
  }

  if (return_to_zero_on_activate_ && enable_motor_output_) {
    return_to_zero();
    if (feedback_fault_latched_) {
      RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                   "Activation aborted during automatic return_to_zero().");
      return CallbackReturn::ERROR;
    }
  } else if (return_to_zero_on_activate_ && !enable_motor_output_) {
    RCLCPP_WARN(
        rclcpp::get_logger("OpenArmHW"),
        "Skipping automatic return_to_zero(): motor output is disabled.");
  } else {
    RCLCPP_WARN(rclcpp::get_logger("OpenArmHW"),
                "Skipping automatic return_to_zero() on activation.");
  }

  // Prevent a startup jump: initialize commanded positions to the current state
  // before ros2_control begins sending position commands.
  if (read(rclcpp::Time(0, 0, RCL_ROS_TIME),
           rclcpp::Duration::from_seconds(0.0)) !=
      hardware_interface::return_type::OK) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                 "Activation aborted because motor feedback is not healthy.");
    return CallbackReturn::ERROR;
  }
  for (size_t i = 0;
       i < ARM_DOF && i < pos_commands_.size() && i < pos_states_.size(); ++i) {
    pos_commands_[i] = pos_states_[i];
    vel_commands_[i] = 0.0;
    tau_commands_[i] = 0.0;
  }
  if (hand_ && joint_names_.size() > ARM_DOF &&
      pos_commands_.size() > ARM_DOF && pos_states_.size() > ARM_DOF) {
    pos_commands_[ARM_DOF] = pos_states_[ARM_DOF];
    vel_commands_[ARM_DOF] = 0.0;
    tau_commands_[ARM_DOF] = 0.0;
    // The activation read above has already validated the complete HexMovr
    // feedback set, including the gripper.  Keep a short startup hold window
    // so a controller's default command (often zero) cannot overwrite the
    // measured right-gripper position before the controller is ready.
    gripper_command_initialized_ = false;
    gripper_startup_hold_active_ = gripper_state_valid_;
    gripper_startup_raw_command_ = gripper_raw_state_;
    gripper_valid_samples_ = gripper_state_valid_ ? 1 : 0;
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
  gripper_state_valid_ = false;
  gripper_raw_state_ = 0.0;
  gripper_startup_raw_command_ = 0.0;
  gripper_valid_samples_ = 0;
  missed_feedback_cycles_ = 0;
  feedback_fault_latched_ = false;
  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"), "OpenArm V10 deactivated");
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type OpenArmHW::read(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  std::vector<MotorStateSample> motor_states;
  motor_backend_->read(*openarm_, hand_, motor_states);

  if (motor_protocol_ == MotorProtocol::Hexmovr) {
    const size_t expected_states = ARM_DOF + (hand_ ? 1 : 0);
    bool feedback_complete = motor_states.size() >= expected_states;
    bool driver_fault = false;
    size_t first_invalid = expected_states;
    uint8_t first_fault_code = 0;
    for (size_t i = 0; i < expected_states && i < motor_states.size(); ++i) {
      if (!motor_states[i].valid && first_invalid == expected_states) {
        first_invalid = i;
        feedback_complete = false;
      }
      if (motor_states[i].fault_code != 0 && !driver_fault) {
        driver_fault = true;
        first_fault_code = motor_states[i].fault_code;
      }
    }

    if (driver_fault) {
      if (!feedback_fault_latched_) {
        RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                     "HexMovr driver fault detected (fault_code=0x%02x); "
                     "stopping motor output.",
                     first_fault_code);
        motor_backend_->deactivate(*openarm_);  // sends protocol 0xCF
        feedback_fault_latched_ = true;
      }
      return hardware_interface::return_type::ERROR;
    }

    if (!feedback_complete) {
      ++missed_feedback_cycles_;
      if (missed_feedback_cycles_ >= feedback_timeout_cycles_) {
        const std::string feedback_detail =
            first_invalid < expected_states
                ? " (first missing motor index " +
                      std::to_string(first_invalid) + ")"
                : "";
        RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                     "HexMovr feedback timeout after %u consecutive cycles%s; "
                     "stopping motor output.",
                     missed_feedback_cycles_, feedback_detail.c_str());
        motor_backend_->deactivate(*openarm_);  // sends protocol 0xCF
        feedback_fault_latched_ = true;
        return hardware_interface::return_type::ERROR;
      }
      if (missed_feedback_cycles_ == 1) {
        RCLCPP_WARN(
            rclcpp::get_logger("OpenArmHW"),
            "HexMovr feedback incomplete; will stop after %u consecutive "
            "missed cycles.",
            feedback_timeout_cycles_);
      }
    } else {
      missed_feedback_cycles_ = 0;
    }
  }

  if (feedback_fault_latched_) {
    return hardware_interface::return_type::ERROR;
  }

  for (size_t i = 0; i < ARM_DOF && i < motor_states.size(); ++i) {
    if (motor_protocol_ == MotorProtocol::Hexmovr) {
      const double raw_position =
          hexmovr_raw_arm_position_valid_[i]
              ? nearest_equivalent_to_reference(motor_states[i].position,
                                                hexmovr_raw_arm_positions_[i])
              : motor_states[i].position;
      hexmovr_raw_arm_positions_[i] = raw_position;
      hexmovr_raw_arm_position_valid_[i] = true;
      pos_states_[i] = arm_motor_to_joint_position(i, raw_position);
    } else {
      pos_states_[i] = motor_states[i].position;
    }
    vel_states_[i] = motor_states[i].velocity;
    tau_states_[i] = motor_states[i].effort;
  }

  // Read gripper state if enabled
  if (hand_ && joint_names_.size() > ARM_DOF && motor_states.size() > ARM_DOF) {
    // HexMovr fast-state reports a single-turn position (0..2*pi), while
    // the V2 pinch-gripper joint is represented around zero and the right
    // arm's open side is negative (about -0.785 rad).  Without choosing the
    // equivalent angle nearest the previous sample, an open gripper changes
    // from -0.785 to +5.498 rad on the first fast-state frame.  That false
    // jump is then fed back as a real MIT target and can close/rotate the
    // gripper during controller activation.
    const double signed_candidate =
        motor_radians_to_joint(motor_states[ARM_DOF].position);
    double continuous_candidate =
        gripper_state_valid_ ? nearest_equivalent_to_reference(
                                   signed_candidate, gripper_raw_state_)
                             : signed_candidate;
    if (ee_type_ == "pinch_gripper") {
      // Normalize the first multi-turn sample into the model's valid branch.
      // The bimanual V2 model mirrors the left gripper, so its valid branch is
      // positive while the right gripper's is negative.
      const double model_branch_center =
          contains_case_insensitive(arm_prefix_, "left") ? 0.3927 : -0.3927;
      continuous_candidate = nearest_equivalent_to_reference(
          continuous_candidate, model_branch_center);
    }
    const double raw_candidate = gripper_unwrap_raw_joint(continuous_candidate);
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
  if (feedback_fault_latched_) {
    return hardware_interface::return_type::ERROR;
  }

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
  std::vector<double> gravity_torques;
  if (gravity_compensation_enabled_) {
    std::string gravity_error;
    if (!gravity_compensator_.compute(pos_states_, gravity_torques,
                                      gravity_error)) {
      RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                   "Gravity compensation calculation failed: %s",
                   gravity_error.c_str());
      return hardware_interface::return_type::ERROR;
    }
  }
  for (size_t i = 0; i < ARM_DOF; ++i) {
    if (gravity_compensation_free_mode_) {
      // No position controller is expected in free mode.  Track the measured
      // position every cycle so the MIT position term contributes essentially
      // zero torque while the gravity feedforward term remains active.
      pos_commands_[i] = pos_states_[i];
      vel_commands_[i] = 0.0;
      tau_commands_[i] = 0.0;
    }
    const double command_position =
        motor_protocol_ == MotorProtocol::Hexmovr
            ? arm_joint_to_motor_position(i, pos_commands_[i])
            : pos_commands_[i];
    const double hold_position = motor_protocol_ == MotorProtocol::Hexmovr &&
                                         hexmovr_raw_arm_position_valid_[i]
                                     ? hexmovr_raw_arm_positions_[i]
                                     : pos_states_[i];
    if (joint_output_enabled_[i]) {
      double feedforward_torque = 0.0;
      if (gravity_compensation_enabled_ && i < gravity_torques.size()) {
        feedforward_torque = gravity_torques[i] * gravity_compensation_scale_ *
                             gravity_joint_scales_[i];
        const double torque_limit = gravity_joint_limits_[i] > 0.0
                                        ? gravity_joint_limits_[i]
                                        : gravity_compensation_torque_limit_;
        feedforward_torque =
            std::clamp(feedforward_torque, -torque_limit, torque_limit);
      }
      const double command_kp = gravity_compensation_free_mode_ ? 0.0 : kp_[i];
      const double command_kd = gravity_compensation_free_mode_ ? 0.0 : kd_[i];
      commands.push_back({command_kp, command_kd, command_position,
                          vel_commands_[i],
                          tau_commands_[i] + feedforward_torque});
    } else {
      commands.push_back({0.0, 0.0, hold_position, 0.0, 0.0});
    }
  }

  if (hand_ && joint_names_.size() > ARM_DOF) {
    if (motor_protocol_ == MotorProtocol::Hexmovr) {
      // Keep the measured position for several complete feedback cycles.
      // The trajectory controller may still be activating during the first
      // cycle and its command interface can contain the URDF initial value
      // (zero, which is the closed limit for the right V2 gripper).
      if (!gripper_command_initialized_ && gripper_state_valid_ &&
          gripper_valid_samples_ >= 5) {
        pos_commands_[ARM_DOF] = pos_states_[ARM_DOF];
        gripper_startup_raw_command_ = gripper_raw_state_;
        gripper_startup_hold_active_ = true;
        gripper_command_initialized_ = true;
      }
      if (!gripper_command_initialized_) {
        // Never use zero as a pre-feedback target: for the right v2 gripper
        // zero is the closed limit.  Hold the last measured raw position until
        // the startup feedback window completes instead.
        commands.push_back(
            {gripper_kp_, gripper_kd_, gripper_raw_state_, 0.0, 0.0});
        motor_backend_->write(*openarm_, commands);
        openarm_->recv_all(1000);
        return hardware_interface::return_type::OK;
      }
    }

    double raw_joint_command = 0.0;
    if (gravity_compensation_free_mode_) {
      raw_joint_command = pos_states_[ARM_DOF];
    } else if (gripper_startup_hold_active_ &&
               std::abs(pos_commands_[ARM_DOF] - pos_states_[ARM_DOF]) < 1e-3) {
      raw_joint_command = gripper_startup_raw_command_;
    } else {
      gripper_startup_hold_active_ = false;
      raw_joint_command = pos_commands_[ARM_DOF];
    }
    const double motor_command = joint_to_motor_radians(raw_joint_command);
    const double command_gripper_kp =
        gravity_compensation_free_mode_ ? 0.0 : gripper_kp_;
    const double command_gripper_kd =
        gravity_compensation_free_mode_ ? 0.0 : gripper_kd_;
    commands.push_back(
        {command_gripper_kp, command_gripper_kd, motor_command, 0.0, 0.0});
  }

  motor_backend_->write(*openarm_, commands);
  openarm_->recv_all(1000);
  return hardware_interface::return_type::OK;
}

void OpenArmHW::return_to_zero() {
  if (!enable_motor_output_) {
    RCLCPP_WARN(rclcpp::get_logger("OpenArmHW"),
                "return_to_zero() ignored because motor output is disabled.");
    return;
  }
  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"), "Returning to zero position...");

  std::vector<MotorStateSample> motor_states;
  motor_backend_->read(*openarm_, hand_, motor_states);

  if (motor_protocol_ == MotorProtocol::Hexmovr) {
    const size_t expected_states = ARM_DOF + (hand_ ? 1 : 0);
    bool healthy = motor_states.size() >= expected_states;
    uint8_t fault_code = 0;
    for (size_t i = 0; i < expected_states && i < motor_states.size(); ++i) {
      healthy = healthy && motor_states[i].valid;
      fault_code = fault_code == 0 ? motor_states[i].fault_code : fault_code;
    }
    if (!healthy || fault_code != 0) {
      RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                   "Cannot return to zero: HexMovr feedback is %s%s.",
                   healthy ? "valid" : "missing",
                   fault_code != 0 ? " and a driver fault is present" : "");
      motor_backend_->deactivate(*openarm_);  // sends protocol 0xCF
      feedback_fault_latched_ = true;
      return;
    }
  }

  std::vector<double> start_pos(ARM_DOF, 0.0);
  std::vector<double> start_raw_pos(ARM_DOF, 0.0);
  for (size_t i = 0; i < ARM_DOF && i < motor_states.size(); ++i) {
    start_raw_pos[i] = motor_states[i].position;
    start_pos[i] =
        motor_protocol_ == MotorProtocol::Hexmovr
            ? arm_motor_to_joint_position(i, motor_states[i].position)
            : motor_states[i].position;
  }

  const int steps = 200;
  const int step_ms = 10;

  for (int step = 0; step <= steps; ++step) {
    double t = static_cast<double>(step) / steps;
    std::vector<MotorCommandSample> commands;
    for (size_t i = 0; i < ARM_DOF; ++i) {
      double target = start_pos[i] + t * (ZERO_POSITION[i] - start_pos[i]);
      const double motor_target =
          motor_protocol_ == MotorProtocol::Hexmovr
              ? nearest_equivalent_to_reference(target, start_raw_pos[i])
              : target;
      commands.push_back({kp_[i], kd_[i], motor_target, 0.0, 0.0});
    }
    if (hand_) {
      // V2 pinch grippers use a revolute joint whose closed position is 0.0
      // rad.  The 0.044 m target belongs to the legacy parallel-link
      // gripper and would be outside the right pinch-gripper joint limits.
      const double gripper_zero =
          ee_type_ == "pinch_gripper" ? 0.0 : GRIPPER_JOINT_0_POSITION;
      commands.push_back({GRIPPER_KP, GRIPPER_KD,
                          joint_to_motor_radians(gripper_zero), 0.0, 0.0});
    }

    motor_backend_->write(*openarm_, commands);
    openarm_->recv_all();
    // Return-to-zero is itself a motion sequence.  Re-check feedback during
    // the sequence so a CAN disconnect or driver fault cannot leave the loop
    // sending stale MIT targets for the remaining steps.
    if (step % 10 == 0 || step == steps) {
      if (read(rclcpp::Time(0, 0, RCL_ROS_TIME),
               rclcpp::Duration::from_seconds(step_ms * 0.01)) !=
          hardware_interface::return_type::OK) {
        RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                     "Aborting return_to_zero() because feedback failed.");
        return;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(step_ms));
  }

  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"), "Reached zero position");
}

void OpenArmHW::configure_arm_joint_limits() {
  if (contains_case_insensitive(arm_prefix_, "left")) {
    arm_joint_limits_ = kLeftArmJointLimits;
  } else {
    arm_joint_limits_ = kRightArmJointLimits;
  }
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

double OpenArmHW::arm_motor_to_joint_position(size_t joint_index,
                                              double motor_position) const {
  if (joint_index >= arm_joint_limits_.size()) {
    return motor_position;
  }
  return equivalent_inside_limit(motor_position,
                                 arm_joint_limits_[joint_index]);
}

double OpenArmHW::arm_joint_to_motor_position(size_t joint_index,
                                              double joint_position) const {
  if (joint_index >= hexmovr_raw_arm_positions_.size() ||
      !hexmovr_raw_arm_position_valid_[joint_index]) {
    return joint_position;
  }
  return nearest_equivalent_to_reference(
      joint_position, hexmovr_raw_arm_positions_[joint_index]);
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
      std::abs(GRIPPER_JOINT_0_POSITION * (kTwoPi / GRIPPER_MOTOR_1_RADIANS));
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
