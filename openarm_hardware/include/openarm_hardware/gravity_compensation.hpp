// Copyright 2026 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <kdl/chain.hpp>
#include <kdl/chainidsolver_recursive_newton_euler.hpp>
#include <kdl/jntarray.hpp>
#include <kdl_parser/kdl_parser.hpp>

namespace openarm_hardware {

/**
 * @brief URDF/KDL gravity feedforward for one OpenArm chain.
 *
 * This class is intentionally opt-in.  It only computes the gravity torque
 * for the seven arm joints; the CAN protocol and MIT command format remain
 * unchanged.  The caller is responsible for applying the configured scale
 * and safety limit before sending the torque.
 */
class GravityCompensator {
 public:
  GravityCompensator() = default;

  bool configure(const std::string& model_file,
                 const std::string& base_link,
                 const std::string& tip_link,
                 double gravity_acceleration,
                 double payload_mass,
                 double payload_x,
                 double payload_y,
                 double payload_z,
                 std::string& error);

  bool compute(const std::vector<double>& joint_positions,
               std::vector<double>& torques,
               std::string& error);

  std::size_t joint_count() const { return chain_.getNrOfJoints(); }

 private:
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainIdSolver_RNE> solver_;
  KDL::JntArray q_;
  KDL::JntArray qdot_;
  KDL::JntArray qddot_;
  KDL::JntArray torques_;
  std::vector<KDL::Wrench> external_wrenches_;
};

}  // namespace openarm_hardware
