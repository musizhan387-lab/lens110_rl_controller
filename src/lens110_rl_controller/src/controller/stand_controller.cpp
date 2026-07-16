/*
 * @Description: PD stand controller implementation.
 * @Version: V1.0
 * @Date: 2025-12-08
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#include "lens110_rl_controller/controller/stand_controller.hpp"

#include <algorithm>
#include <iostream>

namespace lens110_rl_controller {

// ======================================================================
//  Static constants
// ======================================================================

const std::vector<std::string> & StandController::policyJointNames() {
  static const std::vector<std::string> names = {
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_upper_joint",
    "left_ankle_lower_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_upper_joint",
    "right_ankle_lower_joint"
  };
  return names;
}

const std::vector<std::string> & StandController::controlledJointNames13() {
  static const std::vector<std::string> names = {
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_upper_joint",
    "left_ankle_lower_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_upper_joint",
    "right_ankle_lower_joint",
    "torso_yaw_joint"
  };
  return names;
}

const std::vector<std::string> & StandController::armJointNames() {
  static const std::vector<std::string> names = {
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint"
  };
  return names;
}

const std::vector<std::string> & StandController::controlledJointNames21() {
  static const std::vector<std::string> names = {
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_upper_joint",
    "left_ankle_lower_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_upper_joint",
    "right_ankle_lower_joint",
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "torso_yaw_joint"
  };
  return names;
}

const std::vector<std::string> & StandController::jointNames() {
  return controlledJointNames13();
}

const std::vector<double> & StandController::armDefaultQ() {
  // All-zero arm defaults — arms start at neutral motor position.
  static const std::vector<double> q = {
    0.4, 0.2, 0.0, 0.8,
    -0.4, -0.2, 0.0, 0.8
  };
  return q;
}

/// Stand pose (YAML init_state.stand_joint_angle, ankles 0.26).
const std::vector<double> & StandController::defaultPolicyQ() {
  static const std::vector<double> q = {
    -0.14, -0.01, -0.10,  0.36,  0.26,  0.26,
    -0.14,  0.01,  0.10,  0.36,  0.26,  0.26
  };
  return q;
}

/// Walk pose (YAML init_state.default_joint_angle, ankles 0.29).
const std::vector<double> & StandController::walkDefaultPolicyQ() {
  static const std::vector<double> q = {
    -0.14, -0.01, -0.10,  0.36,  0.29,  0.29,
    -0.14,  0.01,  0.10,  0.36,  0.29,  0.29
  };
  return q;
}

const std::vector<double> & StandController::jointDirection() {
  static const std::vector<double> dir = {
     1.0,  1.0, -1.0, -1.0,  1.0, -1.0,
    -1.0,  1.0, -1.0,  1.0, -1.0,  1.0
  };
  return dir;
}

std::vector<double> StandController::defaultRealQ() {
  const auto & policy = defaultPolicyQ();
  const auto & dir = jointDirection();
  std::vector<double> real(13, 0.0);
  for (size_t i = 0; i < 12; ++i) {
    real[i] = dir[i] * policy[i];
  }
  real[12] = 0.0;  // torso_yaw → 0
  return real;
}

std::vector<double> StandController::walkDefaultRealQ() {
  const auto & policy = walkDefaultPolicyQ();
  const auto & dir = jointDirection();
  std::vector<double> real(13, 0.0);
  for (size_t i = 0; i < 12; ++i) {
    real[i] = dir[i] * policy[i];
  }
  real[12] = 0.0;  // torso_yaw → 0
  return real;
}

std::vector<double> StandController::defaultRealQ21() {
  const auto leg_torso = defaultRealQ();
  const auto & arm_default = armDefaultQ();
  std::vector<double> real;
  real.reserve(21);
  real.insert(real.end(), leg_torso.begin(), leg_torso.begin() + 12);
  real.insert(real.end(), arm_default.begin(), arm_default.end());
  real.push_back(leg_torso[12]);
  return real;
}

std::vector<double> StandController::walkDefaultRealQ21() {
  const auto leg_torso = walkDefaultRealQ();
  const auto & arm_default = armDefaultQ();
  std::vector<double> real;
  real.reserve(21);
  real.insert(real.end(), leg_torso.begin(), leg_torso.begin() + 12);
  real.insert(real.end(), arm_default.begin(), arm_default.end());
  real.push_back(leg_torso[12]);
  return real;
}

const std::vector<double> & StandController::standKp() {
  static const std::vector<double> kp = {
    400.0, 500.0, 300.0, 400.0, 100.0, 100.0,
    400.0, 500.0, 300.0, 400.0, 100.0, 100.0,
    100.0
  };
  return kp;
}

const std::vector<double> & StandController::standKd() {
  static const std::vector<double> kd = {
    5.0, 5.0, 5.0, 5.0, 5.0, 5.0,
    5.0, 5.0, 5.0, 5.0, 5.0, 5.0,
    5.0
  };
  return kd;
}

const std::vector<double> & StandController::standKp21() {
  static const std::vector<double> kp = {
    400.0, 500.0, 300.0, 400.0, 100.0, 100.0,
    400.0, 500.0, 300.0, 400.0, 100.0, 100.0,
    100.0, 100.0, 100.0, 100.0,
    100.0, 100.0, 100.0, 100.0,
    100.0
  };
  return kp;
}

const std::vector<double> & StandController::standKd21() {
  static const std::vector<double> kd = {
    5.0, 5.0, 5.0, 5.0, 5.0, 5.0,
    5.0, 5.0, 5.0, 5.0, 5.0, 5.0,
    2.0, 2.0, 2.0, 2.0,
    2.0, 2.0, 2.0, 2.0,
    5.0
  };
  return kd;
}

const std::vector<double> & StandController::walkKp21() {
  static const std::vector<double> kp = {
    40.0, 40.0, 40.0, 40.0, 5.0, 5.0,
    40.0, 40.0, 40.0, 40.0, 5.0, 5.0,
    20.0, 20.0, 20.0, 20.0,
    20.0, 20.0, 20.0, 20.0,
    100.0
  };
  return kp;
}

const std::vector<double> & StandController::walkKd21() {
  static const std::vector<double> kd = {
    5.0, 5.0, 5.0, 5.0, 5.0, 5.0,
    5.0, 5.0, 5.0, 5.0, 5.0, 5.0,
    1.0, 1.0, 1.0, 1.0,
    1.0, 1.0, 1.0, 1.0,
    5.0
  };
  return kd;
}

// ======================================================================
//  Constructor
// ======================================================================

StandController::StandController() {
  default_real_q_ = defaultRealQ();
}

// ======================================================================
//  Initialise with current positions
// ======================================================================

void StandController::initialize(const std::vector<double> & current_q) {
  start_q_ = current_q;
  state_ = HOLD_CURRENT;
  step_counter_ = 0;
}

// ======================================================================
//  Tick — advance one control step
// ======================================================================

std::vector<double> StandController::step() {
  step_counter_++;

  switch (state_) {
    // ----------------------------------------------------------------
    //  HOLD_CURRENT: keep the start pose
    // ----------------------------------------------------------------
    case HOLD_CURRENT: {
      int total = kHoldCurrentSec * kTargetHz;
      if (step_counter_ >= total) {
        step_counter_ = 1;
        state_ = RAMP;
        // fall through to first ramp step
      } else {
        return start_q_;
      }
    }
    // fallthrough when transitioning

    // ----------------------------------------------------------------
    //  RAMP: linear interpolation start_q → default_real_q
    // ----------------------------------------------------------------
    case RAMP: {
      int total = kRampSec * kTargetHz;
      if (step_counter_ > total) {
        step_counter_ = 1;
        state_ = HOLD_DEFAULT;
        return default_real_q_;
      }
      double alpha = static_cast<double>(step_counter_) / static_cast<double>(total);
      std::vector<double> target(13, 0.0);
      for (size_t i = 0; i < 13; ++i) {
        target[i] = (1.0 - alpha) * start_q_[i] + alpha * default_real_q_[i];
      }
      return target;
    }

    // ----------------------------------------------------------------
    //  HOLD_DEFAULT: keep the default stand pose
    // ----------------------------------------------------------------
    case HOLD_DEFAULT: {
      int total = kHoldDefaultSec * kTargetHz;
      if (step_counter_ > total) {
        state_ = FINISHED;
        return default_real_q_;
      }
      return default_real_q_;
    }

    // ----------------------------------------------------------------
    //  FINISHED
    // ----------------------------------------------------------------
    case FINISHED:
    default:
      return default_real_q_;
  }
}

// ======================================================================
//  Helpers
// ======================================================================

int StandController::phaseTotalSteps() const {
  switch (state_) {
    case HOLD_CURRENT:  return kHoldCurrentSec * kTargetHz;
    case RAMP:          return kRampSec * kTargetHz;
    case HOLD_DEFAULT:  return kHoldDefaultSec * kTargetHz;
    default:            return 0;
  }
}

double StandController::rampAlpha() const {
  if (state_ != RAMP) return (state_ == HOLD_CURRENT ? 0.0 : 1.0);
  int total = kRampSec * kTargetHz;
  return static_cast<double>(step_counter_) / static_cast<double>(total);
}

}  // namespace lens110_rl_controller
