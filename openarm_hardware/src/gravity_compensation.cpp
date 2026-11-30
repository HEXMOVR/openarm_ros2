// Copyright 2026 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

#include "openarm_hardware/gravity_compensation.hpp"

#include <cmath>
#include <sstream>

#include <kdl/frames.hpp>
#include <kdl/rigidbodyinertia.hpp>

namespace openarm_hardware {

bool GravityCompensator::configure(const std::string& model_file,
                                   const std::string& base_link,
                                   const std::string& tip_link,
                                   double gravity_acceleration,
                                   double payload_mass,
                                   double payload_x,
                                   double payload_y,
                                   double payload_z,
                                   std::string& error) {
  if (model_file.empty()) {
    error = "gravity model file is empty";
    return false;
  }
  if (!std::isfinite(gravity_acceleration) || gravity_acceleration <= 0.0) {
    error = "gravity acceleration must be finite and positive";
    return false;
  }
  if (!std::isfinite(payload_mass) || payload_mass < 0.0) {
    error = "gravity payload mass must be finite and non-negative";
    return false;
  }
  if (!std::isfinite(payload_x) || !std::isfinite(payload_y) ||
      !std::isfinite(payload_z)) {
    error = "gravity payload offset must be finite";
    return false;
  }

  KDL::Tree tree;
  if (!kdl_parser::treeFromFile(model_file, tree)) {
    error = "failed to parse gravity model file '" + model_file + "'";
    return false;
  }
  if (!tree.getChain(base_link, tip_link, chain_)) {
    error = "gravity model has no chain from '" + base_link + "' to '" +
            tip_link + "'";
    return false;
  }
  if (chain_.getNrOfJoints() != 7) {
    std::ostringstream stream;
    stream << "gravity chain has " << chain_.getNrOfJoints()
           << " joints; expected 7";
    error = stream.str();
    return false;
  }

  // A payload is represented as a fixed virtual segment at the selected tip.
  // This keeps the arm model in the URDF while allowing a measured tool/load
  // mass and center-of-mass offset to be tuned independently.
  if (payload_mass > 0.0) {
    const KDL::RigidBodyInertia payload_inertia(
        payload_mass, KDL::Vector(payload_x, payload_y, payload_z),
        KDL::RotationalInertia::Zero());
    chain_.addSegment(KDL::Segment("gravity_payload", KDL::Joint(KDL::Joint::None),
                                   KDL::Frame::Identity(), payload_inertia));
  }

  solver_ = std::make_unique<KDL::ChainIdSolver_RNE>(
      chain_, KDL::Vector(0.0, 0.0, -gravity_acceleration));
  const auto joint_count = chain_.getNrOfJoints();
  q_ = KDL::JntArray(joint_count);
  qdot_ = KDL::JntArray(joint_count);
  qddot_ = KDL::JntArray(joint_count);
  torques_ = KDL::JntArray(joint_count);
  external_wrenches_.assign(chain_.getNrOfSegments(), KDL::Wrench::Zero());
  return true;
}

bool GravityCompensator::compute(const std::vector<double>& joint_positions,
                                 std::vector<double>& torques,
                                 std::string& error) {
  if (!solver_) {
    error = "gravity compensator is not configured";
    return false;
  }
  if (joint_positions.size() < joint_count()) {
    error = "gravity input has fewer than seven joint positions";
    return false;
  }
  for (std::size_t index = 0; index < joint_count(); ++index) {
    if (!std::isfinite(joint_positions[index])) {
      error = "gravity input contains a non-finite joint position";
      return false;
    }
    q_(index) = joint_positions[index];
    qdot_(index) = 0.0;
    qddot_(index) = 0.0;
  }

  const int result = solver_->CartToJnt(q_, qdot_, qddot_, external_wrenches_,
                                        torques_);
  if (result < 0) {
    error = "KDL gravity solver failed with code " + std::to_string(result);
    return false;
  }
  torques.resize(joint_count());
  for (std::size_t index = 0; index < joint_count(); ++index) {
    if (!std::isfinite(torques_(index))) {
      error = "KDL gravity solver returned a non-finite torque";
      return false;
    }
    torques[index] = torques_(index);
  }
  return true;
}

}  // namespace openarm_hardware
