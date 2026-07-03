/*
 * @Description: PD stand controller — ramps from current pose to default stand pose.
 * @Version: V1.0
 * @Date: 2025-12-08
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#ifndef LENS110_RL_CONTROLLER__CONTROLLER__STAND_CONTROLLER_HPP_
#define LENS110_RL_CONTROLLER__CONTROLLER__STAND_CONTROLLER_HPP_

#include <string>
#include <vector>

namespace lens110_rl_controller {

class StandController {
public:
  /// Controller state machine phases.
  enum State {
    HOLD_CURRENT,   ///< Hold the current (start) pose for 1 s.
    RAMP,           ///< Linearly interpolate to the default stand pose (8 s).
    HOLD_DEFAULT,   ///< Hold the default stand pose (20 s).
    FINISHED        ///< Sequence complete.
  };

  /// Nominal joint order used by all LENS110 leg controllers.
  static const std::vector<std::string> & jointNames();

  /// Default stand pose in policy coordinates (12 leg joints, YAML stand_joint_angle).
  static const std::vector<double> & defaultPolicyQ();

  /// Default walk pose in policy coordinates (12 leg joints, YAML default_joint_angle).
  static const std::vector<double> & walkDefaultPolicyQ();

  /// Joint direction mapping: real_q = direction * policy_q.
  static const std::vector<double> & jointDirection();

  /// Real (motor) default stand pose, computed from stand policy + directions.
  static std::vector<double> defaultRealQ();

  /// Real (motor) default walk pose, computed from walk policy + directions.
  static std::vector<double> walkDefaultRealQ();

  /// Stand Kp gains (13 joints).
  static const std::vector<double> & standKp();

  /// Stand Kd gains (13 joints).
  static const std::vector<double> & standKd();

  /// Timing constants.
  static constexpr int kTargetHz = 100;
  static constexpr int kHoldCurrentSec = 1;
  static constexpr int kRampSec = 8;
  static constexpr int kHoldDefaultSec = 20;

  StandController();

  /// Initialise with the current (measured) joint positions.
  void initialize(const std::vector<double> & current_q);

  /// Advance the state machine by one tick and return the target position
  /// vector (13 elements). Call at 100 Hz.
  std::vector<double> step();

  /// Current state.
  State getState() const { return state_; }

  /// True once the sequence is complete.
  bool isFinished() const { return state_ == FINISHED; }

  /// Current step index within the phase.
  int stepCounter() const { return step_counter_; }

  /// Total steps in the current phase.
  int phaseTotalSteps() const;

  /// Fraction through the ramp phase [0, 1] (valid only during RAMP).
  double rampAlpha() const;

private:
  State state_{HOLD_CURRENT};
  int step_counter_{0};

  std::vector<double> start_q_;        ///< Measured pose at init.
  std::vector<double> default_real_q_; ///< Target stand pose (real coords).
};

}  // namespace lens110_rl_controller

#endif  // LENS110_RL_CONTROLLER__CONTROLLER__STAND_CONTROLLER_HPP_
