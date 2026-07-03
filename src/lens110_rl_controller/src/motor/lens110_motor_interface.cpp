/*
 * @Description: LENS110 motor interface implementation.
 * @Version: V1.0
 * @Date: 2025-12-08
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#include "lens110_rl_controller/motor/lens110_motor_interface.hpp"

namespace lens110_rl_controller {

// ======================================================================
//  Static helpers
// ======================================================================

bool Lens110MotorInterface::loadActuatorParamsConfig(
    const std::string & params_file) {
  return ActuatorController::loadActuatorParamsConfig(params_file);
}

// ======================================================================
//  Instance methods
// ======================================================================

bool Lens110MotorInterface::initCanIdAndEthercatRelation(
    const std::string & ethercat_device,
    const std::string & config_file,
    int send_frequency) {
  initialized_ = controller_.initCanIdAndEthercatRelation(
      ethercat_device, config_file, send_frequency);
  return initialized_;
}

int Lens110MotorInterface::disableMotor(
    const std::vector<std::string> & joint_names) {
  return controller_.disableMotor(joint_names);
}

int Lens110MotorInterface::setMotorMode(
    const std::vector<std::string> & joint_names,
    const std::vector<MotorModeEnum> & modes) {
  return controller_.setMotorMode(joint_names, modes);
}

int Lens110MotorInterface::enableMotor(
    const std::vector<std::string> & joint_names) {
  return controller_.enableMotor(joint_names);
}

int Lens110MotorInterface::getCurrentPosition(
    const std::vector<std::string> & joint_names,
    std::vector<double> & positions) {
  return controller_.getCurrentPosition(joint_names, positions);
}

int Lens110MotorInterface::setTargetMit(
    const std::vector<std::string> & joint_names,
    const std::vector<double> & positions,
    const std::vector<double> & velocities,
    const std::vector<double> & torques,
    const std::vector<double> & kps,
    const std::vector<double> & kds) {
  return controller_.setTargetMit(joint_names, positions, velocities,
                                  torques, kps, kds);
}

}  // namespace lens110_rl_controller
