/*
 * @Description: Observation builder — constructs stacked obs for ONNX policy.
 * @Version: V1.0
 * @Date: 2025-12-08
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#ifndef LENS110_RL_CONTROLLER__POLICY__OBS_BUILDER_HPP_
#define LENS110_RL_CONTROLLER__POLICY__OBS_BUILDER_HPP_

#include <cstddef>
#include <vector>

namespace lens110_rl_controller {

class ObsBuilder {
public:
  /// Scale constants (from robot config).
  static constexpr double kLinVelScale = 2.0;
  static constexpr double kAngVelScale = 1.0;
  static constexpr double kDofPosScale = 1.0;
  static constexpr double kDofVelScale = 0.05;

  /// Policy cycle time (seconds).
  static constexpr double kCycleTime = 1.28;

  /// Construct with the frame_stack read from the ONNX model.
  explicit ObsBuilder(int frame_stack);

  /// Reset internal state (clears history buffer).
  void reset();

  /// Build one stacked policy_input vector from the current single-frame
  /// observation.  The new frame is pushed into the history buffer.
  /// @param phase_time  Clock in [0, cycle_time).
  /// @param cmd_vx      Commanded forward velocity (m/s).
  /// @param cmd_vy      Commanded lateral velocity (m/s).
  /// @param cmd_dyaw    Commanded yaw rate (rad/s).
  /// @param static_stand 1.0 = stand, 0.0 = walk.
  /// @param policy_q     Current joint positions in *policy* coordinates (12).
  /// @param default_policy_q  Default stand pose in policy coordinates (12).
  /// @param policy_dq    Current joint velocities in policy coordinates (12).
  /// @param last_action  Previous action vector (12).
  /// @param gyro_x       IMU angular velocity x [rad/s].
  /// @param gyro_y       IMU angular velocity y [rad/s].
  /// @param gyro_z       IMU angular velocity z [rad/s].
  /// @param roll         Roll angle from quaternion [rad].
  /// @param pitch        Pitch angle from quaternion [rad].
  /// @param yaw          Yaw angle from quaternion [rad].
  /// @param static_stand_mode  If true, force obs[0:6]=[0,0,0,0,0,1]
  ///                           regardless of phase_time / cmd / static_stand.
  /// @return             Stacked observation ready for ONNX inference.
  std::vector<float> buildObs(
      double phase_time,
      double cmd_vx, double cmd_vy, double cmd_dyaw,
      double static_stand,
      const std::vector<double> & policy_q,
      const std::vector<double> & default_policy_q,
      const std::vector<double> & policy_dq,
      const std::vector<float> & last_action,
      double gyro_x, double gyro_y, double gyro_z,
      double roll, double pitch, double yaw,
      bool static_stand_mode = false);

  /// Build a single-frame obs (48 floats) — useful for debugging.
  /// @param static_stand_mode  If true, force obs[0:6]=[0,0,0,0,0,1].
  std::vector<float> buildSingleFrame(
      double phase_time,
      double cmd_vx, double cmd_vy, double cmd_dyaw,
      double static_stand,
      const std::vector<double> & policy_q,
      const std::vector<double> & default_policy_q,
      const std::vector<double> & policy_dq,
      const std::vector<float> & last_action,
      double gyro_x, double gyro_y, double gyro_z,
      double roll, double pitch, double yaw,
      bool static_stand_mode = false) const;

  int frameStack() const { return frame_stack_; }
  int inputDim() const { return frame_stack_ * 48; }

private:
  int frame_stack_;
  std::vector<float> history_buffer_;  ///< [frame_stack_ * 48], oldest first.
  int write_head_{0};                  ///< Where to write the next frame.
  bool buffer_filled_{false};          ///< True after first wrap-around.
};

}  // namespace lens110_rl_controller

#endif  // LENS110_RL_CONTROLLER__POLICY__OBS_BUILDER_HPP_
