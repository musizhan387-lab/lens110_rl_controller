/*
 * @Description: Test node for PD stand — replicates the flow from
 *               tools/reference_test_ramp_to_default.cpp.
 * @Version: V1.0
 * @Date: 2025-12-08
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#include <chrono>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "lens110_rl_controller/controller/stand_controller.hpp"
#include "lens110_rl_controller/motor/lens110_motor_interface.hpp"

using namespace std::chrono_literals;
using lens110_rl_controller::Lens110MotorInterface;
using lens110_rl_controller::StandController;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  std::cout << "================================================" << std::endl;
  std::cout << "  LENS110 ramp to default pose test" << std::endl;
  std::cout << "================================================" << std::endl;

  // ---- config paths (relative to workspace root) ----
  const std::string params_file =
    "src/lens110_rl_controller/third_party/config/actuator_params_config.json";
  const std::string config_file =
    "src/lens110_rl_controller/third_party/config/actuator_config.json";
  const std::string ethercat_device = "enp3s0";

  const auto & leg_joints = StandController::jointNames();
  const auto & stand_kp  = StandController::standKp();
  const auto & stand_kd  = StandController::standKd();

  // ====================================================================
  //  1. Initialise motor interface
  // ====================================================================
  std::cout << "[1/7] Loading actuator params..." << std::endl;
  Lens110MotorInterface::loadActuatorParamsConfig(params_file);

  Lens110MotorInterface motor;

  std::cout << "[2/7] Initialising EtherCAT (" << ethercat_device << ")..."
            << std::endl;
  bool ok = motor.initCanIdAndEthercatRelation(ethercat_device, config_file, 500);
  if (!ok) {
    std::cerr << "ERROR: EtherCAT init failed." << std::endl;
    rclcpp::shutdown();
    return -1;
  }
  std::cout << "       EtherCAT init success." << std::endl;

  // ====================================================================
  //  2. Read current joint positions
  // ====================================================================
  std::cout << "[3/7] Reading current joint positions..." << std::endl;
  std::vector<double> q;
  int ret_q = motor.getCurrentPosition(leg_joints, q);
  if (ret_q != 0 || q.size() < leg_joints.size()) {
    std::cerr << "ERROR: failed to read current q, ret_q=" << ret_q
              << ", q.size()=" << q.size() << std::endl;
    rclcpp::shutdown();
    return -1;
  }

  std::cout << "       Current q:" << std::endl;
  std::cout << std::fixed << std::setprecision(6);
  for (size_t i = 0; i < leg_joints.size(); ++i) {
    std::cout << "         " << leg_joints[i] << "  q=" << q[i] << std::endl;
  }

  // ====================================================================
  //  3. Switch to MIT mode
  // ====================================================================
  std::cout << "[4/7] Disabling motors before mode switch..." << std::endl;
  motor.disableMotor(leg_joints);
  std::this_thread::sleep_for(200ms);

  std::vector<MotorModeEnum> modes(leg_joints.size(), MODE_MIT);
  std::cout << "       Setting motor mode to MODE_MIT..." << std::endl;
  motor.setMotorMode(leg_joints, modes);
  std::this_thread::sleep_for(200ms);

  std::cout << "       Enabling motors..." << std::endl;
  motor.enableMotor(leg_joints);
  std::this_thread::sleep_for(500ms);

  // ====================================================================
  //  4. Run stand controller sequence
  // ====================================================================
  const std::vector<double> target_vel(leg_joints.size(), 0.0);
  const std::vector<double> target_tau(leg_joints.size(), 0.0);

  StandController controller;
  controller.initialize(q);

  constexpr int target_hz = StandController::kTargetHz;
  constexpr auto cycle_time = std::chrono::microseconds(1000000 / target_hz);

  std::cout << "[5/7] Holding current pose for "
            << StandController::kHoldCurrentSec << " s..." << std::endl;

  while (!controller.isFinished()) {
    auto prev_state = controller.getState();

    // Get target positions for this step
    std::vector<double> target_pos = controller.step();

    // Send MIT command
    int ret_cmd = motor.setTargetMit(leg_joints, target_pos, target_vel,
                                     target_tau, stand_kp, stand_kd);
    if (ret_cmd != 0) {
      std::cerr << "[WARN] setTargetMit ret=" << ret_cmd << std::endl;
    }

    // Periodic logging
    auto new_state = controller.getState();

    if (new_state != prev_state) {
      if (new_state == StandController::RAMP) {
        std::cout << "[6/7] Ramping to default pose for "
                  << StandController::kRampSec << " s..." << std::endl;
      } else if (new_state == StandController::HOLD_DEFAULT) {
        std::cout << "[7/7] Holding default pose for "
                  << StandController::kHoldDefaultSec << " s..." << std::endl;
      }
    }

    if (controller.stepCounter() % 100 == 0) {
      motor.getCurrentPosition(leg_joints, q);
      std::cout << std::fixed << std::setprecision(4);
      if (new_state == StandController::RAMP) {
        std::cout << "  ramp step=" << controller.stepCounter()
                  << " alpha=" << controller.rampAlpha()
                  << " | left_hip_pitch q=" << (q.size() > 0 ? q[0] : 0.0)
                  << " target=" << target_pos[0]
                  << " | right_hip_pitch q=" << (q.size() > 6 ? q[6] : 0.0)
                  << " target=" << target_pos[6]
                  << std::endl;
      } else if (new_state == StandController::HOLD_DEFAULT) {
        std::cout << "  hold step=" << controller.stepCounter()
                  << " | left_hip_pitch q=" << (q.size() > 0 ? q[0] : 0.0)
                  << " target=" << target_pos[0]
                  << " | right_hip_pitch q=" << (q.size() > 6 ? q[6] : 0.0)
                  << " target=" << target_pos[6]
                  << std::endl;
      }
    }

    std::this_thread::sleep_for(cycle_time);
  }

  // ====================================================================
  //  5. Clean-up
  // ====================================================================
  std::cout << "       Sequence complete. Disabling motors..." << std::endl;
  motor.disableMotor(leg_joints);
  std::this_thread::sleep_for(300ms);

  std::cout << "================================================" << std::endl;
  std::cout << "  Test finished successfully." << std::endl;
  std::cout << "================================================" << std::endl;

  rclcpp::shutdown();
  return 0;
}
