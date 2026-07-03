/*
 * @Description: LENS110 motor interface — wraps ActuatorController for leg joints.
 * @Version: V1.0
 * @Date: 2025-12-08
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#ifndef LENS110_RL_CONTROLLER__MOTOR__LENS110_MOTOR_INTERFACE_HPP_
#define LENS110_RL_CONTROLLER__MOTOR__LENS110_MOTOR_INTERFACE_HPP_

#include <string>
#include <vector>

#include "actuator_controller.h"
#include "motor_mode_enum.h"

namespace lens110_rl_controller {

class Lens110MotorInterface {
public:
  Lens110MotorInterface() = default;
  ~Lens110MotorInterface() = default;

  // ---- Static helpers (delegate to ActuatorController) ----

  /// Load actuator parameter limits from JSON.
  static bool loadActuatorParamsConfig(const std::string & params_file);

  // ---- Instance methods ----

  /// Initialise EtherCAT master and map CAN IDs from config_file.
  bool initCanIdAndEthercatRelation(const std::string & ethercat_device,
                                    const std::string & config_file,
                                    int send_frequency = 500);

  /// Disable motors for the given joints.
  int disableMotor(const std::vector<std::string> & joint_names);

  /// Set control mode for the given joints.
  int setMotorMode(const std::vector<std::string> & joint_names,
                   const std::vector<MotorModeEnum> & modes);

  /// Enable motors for the given joints.
  int enableMotor(const std::vector<std::string> & joint_names);

  /// Read current joint positions [rad].
  int getCurrentPosition(const std::vector<std::string> & joint_names,
                         std::vector<double> & positions);

  /// Send MIT-mode command: position + velocity + feed-forward torque + Kp/Kd.
  int setTargetMit(const std::vector<std::string> & joint_names,
                   const std::vector<double> & positions,
                   const std::vector<double> & velocities,
                   const std::vector<double> & torques,
                   const std::vector<double> & kps,
                   const std::vector<double> & kds);

  /// Direct access to the underlying controller (for advanced use).
  ActuatorController & controller() { return controller_; }

private:
  ActuatorController controller_;
  bool initialized_{false};
};

}  // namespace lens110_rl_controller

#endif  // LENS110_RL_CONTROLLER__MOTOR__LENS110_MOTOR_INTERFACE_HPP_
