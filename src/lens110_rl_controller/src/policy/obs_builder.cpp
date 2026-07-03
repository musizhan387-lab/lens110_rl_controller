/*
 * @Description: Observation builder implementation.
 * @Version: V1.0
 * @Date: 2025-12-08
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#include "lens110_rl_controller/policy/obs_builder.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace lens110_rl_controller {

ObsBuilder::ObsBuilder(int frame_stack)
    : frame_stack_(frame_stack),
      history_buffer_(frame_stack * 48, 0.0f)
{
  if (frame_stack <= 0) {
    throw std::runtime_error(
        "ObsBuilder: frame_stack must be positive, got " +
        std::to_string(frame_stack));
  }
}

void ObsBuilder::reset() {
  std::fill(history_buffer_.begin(), history_buffer_.end(), 0.0f);
  write_head_ = 0;
  buffer_filled_ = false;
}

// ======================================================================
//  Build single-frame obs (48 floats)
// ======================================================================

std::vector<float> ObsBuilder::buildSingleFrame(
    double phase_time,
    double cmd_vx, double cmd_vy, double cmd_dyaw,
    double static_stand,
    const std::vector<double> & policy_q,
    const std::vector<double> & default_policy_q,
    const std::vector<double> & policy_dq,
    const std::vector<float> & last_action,
    double gyro_x, double gyro_y, double gyro_z,
    double roll, double pitch, double yaw,
    bool static_stand_mode) const
{
  std::vector<float> obs(48, 0.0f);

  if (static_stand_mode) {
    // [0-5] Static stand: phase_sin=0, phase_cos=0, cmd=0, static_stand=1
    obs[0] = 0.0f;
    obs[1] = 0.0f;
    obs[2] = 0.0f;
    obs[3] = 0.0f;
    obs[4] = 0.0f;
    obs[5] = 1.0f;
  } else {
    // [0-1] Phase encoding
    obs[0] = static_cast<float>(std::sin(2.0 * M_PI * phase_time / kCycleTime));
    obs[1] = static_cast<float>(std::cos(2.0 * M_PI * phase_time / kCycleTime));

    // [2-5] Commands
    obs[2] = static_cast<float>(cmd_vx * kLinVelScale);
    obs[3] = static_cast<float>(cmd_vy * kLinVelScale);
    obs[4] = static_cast<float>(cmd_dyaw * kAngVelScale);
    obs[5] = static_cast<float>(static_stand);
  }

  // [6-17] DOF positions (policy coordinate deltas)
  for (std::size_t i = 0; i < 12 && i < policy_q.size() &&
                          i < default_policy_q.size(); ++i) {
    obs[6 + i] = static_cast<float>(
        (policy_q[i] - default_policy_q[i]) * kDofPosScale);
  }

  // [18-29] DOF velocities
  for (std::size_t i = 0; i < 12 && i < policy_dq.size(); ++i) {
    obs[18 + i] = static_cast<float>(policy_dq[i] * kDofVelScale);
  }

  // [30-41] Last action
  for (std::size_t i = 0; i < 12 && i < last_action.size(); ++i) {
    obs[30 + i] = last_action[i];
  }

  // [42-44] Gyro
  obs[42] = static_cast<float>(gyro_x);
  obs[43] = static_cast<float>(gyro_y);
  obs[44] = static_cast<float>(gyro_z);

  // [45-47] RPY
  obs[45] = static_cast<float>(roll);
  obs[46] = static_cast<float>(pitch);
  obs[47] = static_cast<float>(yaw);

  return obs;
}

// ======================================================================
//  Build stacked policy input
// ======================================================================

std::vector<float> ObsBuilder::buildObs(
    double phase_time,
    double cmd_vx, double cmd_vy, double cmd_dyaw,
    double static_stand,
    const std::vector<double> & policy_q,
    const std::vector<double> & default_policy_q,
    const std::vector<double> & policy_dq,
    const std::vector<float> & last_action,
    double gyro_x, double gyro_y, double gyro_z,
    double roll, double pitch, double yaw,
    bool static_stand_mode)
{
  // 1. Build single frame and write into circular buffer
  auto frame = buildSingleFrame(
      phase_time, cmd_vx, cmd_vy, cmd_dyaw, static_stand,
      policy_q, default_policy_q, policy_dq, last_action,
      gyro_x, gyro_y, gyro_z, roll, pitch, yaw,
      static_stand_mode);

  const int single_dim = 48;
  int offset = write_head_ * single_dim;
  std::copy(frame.begin(), frame.end(),
            history_buffer_.begin() + offset);

  write_head_ = (write_head_ + 1) % frame_stack_;
  if (write_head_ == 0) {
    buffer_filled_ = true;
  }

  // 2. Assemble output: oldest_first ordering
  std::vector<float> stacked(frame_stack_ * single_dim, 0.0f);

  if (buffer_filled_) {
    // Buffer has wrapped — linearise from write_head (oldest) to
    // write_head-1 (newest).
    int oldest = write_head_;
    std::copy(history_buffer_.begin() + oldest * single_dim,
              history_buffer_.end(),
              stacked.begin());
    std::copy(history_buffer_.begin(),
              history_buffer_.begin() + oldest * single_dim,
              stacked.begin() + (frame_stack_ - oldest) * single_dim);
  } else {
    // Not filled yet: repeat oldest available frame (slot 0) for missing
    // leading slots, then append actual frames in order.
    int num_written = write_head_;  // frames written so far
    int missing = frame_stack_ - num_written;

    // Pad front with copies of earliest frame
    for (int i = 0; i < missing; ++i) {
      std::copy(history_buffer_.begin(),
                history_buffer_.begin() + single_dim,
                stacked.begin() + i * single_dim);
    }

    // Append actual frames in chronological order
    for (int i = 0; i < num_written; ++i) {
      std::copy(history_buffer_.begin() + i * single_dim,
                history_buffer_.begin() + (i + 1) * single_dim,
                stacked.begin() + (missing + i) * single_dim);
    }
  }

  return stacked;
}

}  // namespace lens110_rl_controller
