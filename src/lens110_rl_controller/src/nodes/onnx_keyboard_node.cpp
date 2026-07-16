/*
 * @Description: ONNX keyboard-controlled node — warmup (stand PD) → policy
 *               (walk PD + ONNX action).  Velocity commands come from /rl_cmd.
 * @Version: V1.0
 * @Date: 2025-12-09
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "lens110_rl_controller/controller/stand_controller.hpp"
#include "lens110_rl_controller/imu/imu_subscriber.hpp"
#include "lens110_rl_controller/motor/lens110_motor_interface.hpp"
#include "lens110_rl_controller/policy/obs_builder.hpp"
#include "lens110_rl_controller/policy/onnx_policy.hpp"

using namespace std::chrono_literals;
using lens110_rl_controller::ImuSubscriber;
using lens110_rl_controller::Lens110MotorInterface;
using lens110_rl_controller::ObsBuilder;
using lens110_rl_controller::OnnxPolicy;
using lens110_rl_controller::StandController;

// ======================================================================
//  Helper: element-wise min / max
// ======================================================================
static void vecMinMax(const std::vector<float> & v,
                      float & vmin, float & vmax) {
  if (v.empty()) { vmin = 0; vmax = 0; return; }
  auto [lo, hi] = std::minmax_element(v.begin(), v.end());
  vmin = *lo;
  vmax = *hi;
}
static void vecMinMax(const std::vector<double> & v,
                      double & vmin, double & vmax) {
  if (v.empty()) { vmin = 0; vmax = 0; return; }
  auto [lo, hi] = std::minmax_element(v.begin(), v.end());
  vmin = *lo;
  vmax = *hi;
}

// ======================================================================
//  Safety limits
// ======================================================================
static constexpr double kMaxImuAgeSec = 12.5;   // if no IMU data for this long, consider IMU stale and disable motors
static constexpr double kMaxTiltRad   = 0.8;

// ======================================================================
//  main
// ======================================================================
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);

  // ---- ROS node + dedicated executor thread ----
  auto ros_node = std::make_shared<rclcpp::Node>("onnx_keyboard_node");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(ros_node);

  std::thread spin_thread([&executor]() {
    executor.spin();
  });

  struct SpinGuard {
    rclcpp::executors::SingleThreadedExecutor & exec;
    std::thread & thr;
    ~SpinGuard() {
      exec.cancel();
      if (thr.joinable()) thr.join();
    }
  } spin_guard{executor, spin_thread};

  // ---- config paths ----
  const std::string params_file =
      "src/lens110_rl_controller/third_party/config/actuator_params_config.json";
  const std::string config_file =
      "src/lens110_rl_controller/third_party/config/actuator_config.json";
  const std::string ethercat_device = "enp3s0";
  const std::string model_path =
      "src/lens110_rl_controller/models/L110_policy_0101.onnx";

  // ---- constants ----
  const auto & policy_joints = StandController::policyJointNames();
  const auto & controlled_joints = StandController::controlledJointNames21();
  const auto & arm_joints = StandController::armJointNames();
  const auto & default_policy_q = StandController::defaultPolicyQ();
  const auto & joint_direction = StandController::jointDirection();
  const auto & arm_default_q = StandController::armDefaultQ();
  const auto & stand_kp = StandController::standKp21();
  const auto & stand_kd = StandController::standKd21();
  const auto default_real_q = StandController::defaultRealQ21();

  // Walk-specific defaults (YAML init_state.default_joint_angle, ankles 0.29)
  const auto & walk_default_policy_q = StandController::walkDefaultPolicyQ();
  const auto walk_default_real_q = StandController::walkDefaultRealQ21();
  const auto & walk_kp = StandController::walkKp21();
  const auto & walk_kd = StandController::walkKd21();

  constexpr int kControlHz = 100;
  constexpr double kDt = 1.0 / static_cast<double>(kControlHz);
  constexpr auto kCycleTimeUs =
      std::chrono::microseconds(1000000 / kControlHz);

  constexpr double kActionScale = 0.25;
  constexpr double kObsClip     = 50.0;

  constexpr double kArmMaxSpeedRadPerSec = 0.5;
  constexpr double kArmCmdTimeoutSec = 1.0;
  // Per-joint arm software limits in controller raw coordinates [rad].
  // These are mechanical limits with a 0.1 rad safety buffer on each side.
  const std::unordered_map<std::string, std::pair<double, double>> arm_limit_by_name = {
    {"left_shoulder_pitch_joint",  {-3.567811,  1.490753}},
    {"left_shoulder_roll_joint",   { 0.020500,  3.118891}},
    {"left_shoulder_yaw_joint",    {-1.822484,  1.827367}},
    {"left_elbow_joint",           {-0.000862,  2.127054}},
    {"right_shoulder_pitch_joint", {-1.477935,  3.570558}},
    {"right_shoulder_roll_joint",  {-3.117975, -0.023857}},
    {"right_shoulder_yaw_joint",   {-1.821874,  1.832555}},
    {"right_elbow_joint",          { 0.003410,  2.131022}}
  };

  auto find_joint_index = [](const std::vector<std::string> & names,
                             const std::string & joint_name) -> size_t {
    auto it = std::find(names.begin(), names.end(), joint_name);
    if (it == names.end()) {
      throw std::runtime_error("joint not found: " + joint_name);
    }
    return static_cast<size_t>(std::distance(names.begin(), it));
  };

  const size_t torso_index = find_joint_index(controlled_joints, "torso_yaw_joint");

  std::unordered_map<std::string, size_t> arm_name_to_slot;
  std::vector<size_t> arm_controlled_indices;
  arm_controlled_indices.reserve(arm_joints.size());
  for (size_t i = 0; i < arm_joints.size(); ++i) {
    arm_name_to_slot.emplace(arm_joints[i], i);
    arm_controlled_indices.push_back(find_joint_index(controlled_joints, arm_joints[i]));
  }

  std::vector<double> arm_lower_limit(arm_default_q.size(), 0.0);
  std::vector<double> arm_upper_limit(arm_default_q.size(), 0.0);
  for (size_t i = 0; i < arm_default_q.size(); ++i) {
    const auto limit_it = arm_limit_by_name.find(arm_joints[i]);
    if (limit_it == arm_limit_by_name.end()) {
      throw std::runtime_error("arm limit not found: " + arm_joints[i]);
    }
    arm_lower_limit[i] = limit_it->second.first;
    arm_upper_limit[i] = limit_it->second.second;
  }

  const std::vector<std::string> default_joint_state_visual_name_map = {
    "left_ankle_upper_joint:=left_ankle_roll_joint",
    "left_ankle_lower_joint:=left_ankle_pitch_joint",
    "right_ankle_upper_joint:=right_ankle_pitch_joint",
    "right_ankle_lower_joint:=right_ankle_roll_joint"
  };
  const auto joint_state_visual_name_map_param =
      ros_node->declare_parameter<std::vector<std::string>>(
          "joint_state_visual_name_map",
          default_joint_state_visual_name_map);

  std::unordered_map<std::string, std::string> joint_state_visual_name_map;
  for (const auto & mapping : joint_state_visual_name_map_param) {
    size_t separator = mapping.find(":=");
    size_t separator_len = 2;
    if (separator == std::string::npos) {
      separator = mapping.find('=');
      separator_len = 1;
    }
    if (separator == std::string::npos) {
      RCLCPP_WARN(ros_node->get_logger(),
                  "Ignoring malformed joint_state_visual_name_map entry '%s'; expected from:=to.",
                  mapping.c_str());
      continue;
    }

    const std::string from = mapping.substr(0, separator);
    const std::string to = mapping.substr(separator + separator_len);
    if (from.empty() || to.empty()) {
      RCLCPP_WARN(ros_node->get_logger(),
                  "Ignoring empty joint_state_visual_name_map entry '%s'.",
                  mapping.c_str());
      continue;
    }
    joint_state_visual_name_map[from] = to;
  }

  std::vector<std::string> joint_state_names = controlled_joints;
  for (auto & name : joint_state_names) {
    const auto it = joint_state_visual_name_map.find(name);
    if (it != joint_state_visual_name_map.end()) {
      name = it->second;
    }
  }

  auto convertToUrdfJointPosition = [](const std::string & joint_name,
                                       double raw_position) -> double {
    static const std::unordered_map<std::string, double> joint_sign = {
      {"left_hip_pitch_joint", 1.0},
      {"left_hip_roll_joint", -1.0},
      {"left_hip_yaw_joint", -1.0},
      {"left_knee_joint", -1.0},
      {"left_ankle_pitch_joint", 1.0},
      {"left_ankle_roll_joint", 1.0},
      {"right_hip_pitch_joint", -1.0},
      {"right_hip_roll_joint", 1.0},
      {"right_hip_yaw_joint", -1.0},
      {"right_knee_joint", 1.0},
      {"right_ankle_pitch_joint", 1.0},
      {"right_ankle_roll_joint", 1.0},
      {"left_shoulder_pitch_joint", 1.0},
      {"left_shoulder_roll_joint", 1.0},
      {"left_shoulder_yaw_joint", 1.0},
      {"left_elbow_joint", -1.0},
      {"right_shoulder_pitch_joint", -1.0},
      {"right_shoulder_roll_joint", 1.0},
      {"right_shoulder_yaw_joint", 1.0},
      {"right_elbow_joint", -1.0},
      {"torso_yaw_joint", 1.0}
    };
    static const std::unordered_map<std::string, double> joint_offset = {
      {"left_ankle_roll_joint", -0.26},
      {"right_ankle_roll_joint", -0.26}
    };

    double sign = 1.0;
    double offset = 0.0;

    const auto sign_it = joint_sign.find(joint_name);
    if (sign_it != joint_sign.end()) {
      sign = sign_it->second;
    }

    const auto offset_it = joint_offset.find(joint_name);
    if (offset_it != joint_offset.end()) {
      offset = offset_it->second;
    }

    return sign * raw_position + offset;
  };

  // ---- /rl_cmd subscriber (replaces hardcoded velocity constants) ----
  std::mutex cmd_mutex;
  double     cmd_vx   = 0.0;
  double     cmd_vy   = 0.0;
  double     cmd_dyaw = 0.0;
  rclcpp::Time last_cmd_time = ros_node->now();

  auto cmd_sub = ros_node->create_subscription<geometry_msgs::msg::Twist>(
      "/rl_cmd",
      rclcpp::QoS(10),
      [&](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(cmd_mutex);
        cmd_vx   = std::clamp(msg->linear.x,  -0.2, 0.3);
        cmd_vy   = std::clamp(msg->linear.y,  -0.1, 0.1);
        cmd_dyaw = std::clamp(msg->angular.z, -0.4, 0.4);
        last_cmd_time = ros_node->now();
      });

  std::cout << "       /rl_cmd subscriber created." << std::endl;

  // ---- /arm_cmd subscriber: absolute arm joint targets in radians ----
  std::mutex arm_mutex;
  std::vector<double> arm_cmd_target = arm_default_q;
  std::vector<double> arm_cmd_filtered = arm_default_q;
  rclcpp::Time last_arm_cmd_time = ros_node->now();
  bool arm_cmd_received = false;
  bool arm_accepting_cmd = true;
  bool arm_timeout_reported = false;

  auto arm_cmd_sub = ros_node->create_subscription<sensor_msgs::msg::JointState>(
      "/arm_cmd",
      rclcpp::QoS(10),
      [&](const sensor_msgs::msg::JointState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(arm_mutex);
        if (!arm_accepting_cmd) {
          RCLCPP_WARN(ros_node->get_logger(),
                      "Ignoring /arm_cmd because controller is in safety stop.");
          return;
        }
        if (msg->name.size() != msg->position.size()) {
          RCLCPP_WARN(ros_node->get_logger(),
                      "Ignoring /arm_cmd: name size (%zu) != position size (%zu).",
                      msg->name.size(), msg->position.size());
          return;
        }

        bool any_valid = false;
        for (size_t i = 0; i < msg->name.size(); ++i) {
          const auto it = arm_name_to_slot.find(msg->name[i]);
          if (it == arm_name_to_slot.end()) {
            RCLCPP_WARN(ros_node->get_logger(),
                        "Ignoring non-arm joint in /arm_cmd: %s",
                        msg->name[i].c_str());
            continue;
          }

          if (!std::isfinite(msg->position[i])) {
            RCLCPP_WARN(ros_node->get_logger(),
                        "Ignoring NaN/Inf /arm_cmd target for %s.",
                        msg->name[i].c_str());
            continue;
          }

          const size_t arm_slot = it->second;
          const double raw_target = msg->position[i];
          const double clamped_target = std::clamp(
              raw_target, arm_lower_limit[arm_slot], arm_upper_limit[arm_slot]);
          if (clamped_target != raw_target) {
            RCLCPP_WARN(ros_node->get_logger(),
                        "Clamped /arm_cmd target for %s from %.6f to %.6f rad.",
                        msg->name[i].c_str(), raw_target, clamped_target);
          }

          arm_cmd_target[arm_slot] = clamped_target;
          any_valid = true;
        }

        if (any_valid) {
          arm_cmd_received = true;
          arm_timeout_reported = false;
          last_arm_cmd_time = ros_node->now();
        }
      });

  std::cout << "       /arm_cmd subscriber created for "
            << arm_joints.size() << " arm joints." << std::endl;

  auto stop_accepting_arm_commands = [&]() {
    std::lock_guard<std::mutex> lock(arm_mutex);
    arm_accepting_cmd = false;
    arm_cmd_target = arm_default_q;
  };

  // ---- policy control parameters ----
  constexpr bool   kEnablePolicyControl = true;
  constexpr double kPolicyAlpha         = 1.0;   // 0: no effect, 1: full ONNX action
  constexpr double kActionClipReal      = 3.0;  // clip ONNX action to real limits before scaling

  // TODO: move to config — straight-line yaw drift compensation bias
  constexpr double kDyawBias = 0.012;

  // ---- static stand state machine ----
  enum class StandMode { WALK, ZERO_SETTLE, STATIC_STAND };
  StandMode stand_mode = StandMode::WALK;
  double    zero_cmd_elapsed = 0.0;   // seconds since cmd became zero
  constexpr double kZeroSettleSec = 0.8;

  auto standModeName = [](StandMode m) -> const char * {
    switch (m) {
      case StandMode::WALK:         return "WALK";
      case StandMode::ZERO_SETTLE:  return "ZERO_SETTLE";
      case StandMode::STATIC_STAND: return "STATIC_STAND";
    }
    return "UNKNOWN";
  };

  // ---- timing ----
  constexpr int kHoldCurrentSteps = kControlHz * 1;   // 1 s
  constexpr int kRampSteps        = kControlHz * 8;   // 8 s
  constexpr int kWarmupHoldSteps  = kControlHz * 2;   // 2 s (warmup hold)

  // ==================================================================
  //  1. Motor init
  // ==================================================================
  std::cout << "================================================" << std::endl;
  std::cout << "  LENS110 ONNX Keyboard Node" << std::endl;
  if (kEnablePolicyControl) {
    std::cout << "  policy_alpha=" << kPolicyAlpha
              << "  action_clip_real=" << kActionClipReal
              << "  (ONNX → motors)" << std::endl;
  } else {
    std::cout << "  DRY-RUN mode (ONNX output read-only)" << std::endl;
  }
  std::cout << "================================================" << std::endl;

  std::cout << "[1/5] Initialising motors..." << std::endl;
  Lens110MotorInterface::loadActuatorParamsConfig(params_file);

  Lens110MotorInterface motor;
  if (!motor.initCanIdAndEthercatRelation(ethercat_device, config_file, 500)) {
    std::cerr << "ERROR: EtherCAT init failed." << std::endl;
    rclcpp::shutdown();
    return -1;
  }
  std::cout << "       OK" << std::endl;

  std::vector<double> real_q;
  if (motor.getCurrentPosition(controlled_joints, real_q) != 0 ||
      real_q.size() < controlled_joints.size()) {
    std::cerr << "ERROR: failed to read joint positions." << std::endl;
    rclcpp::shutdown();
    return -1;
  }

  auto joint_state_pub = ros_node->create_publisher<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::QoS(10));

  auto publish_joint_states = [&]() {
    if (real_q.size() < controlled_joints.size()) {
      return;
    }

    sensor_msgs::msg::JointState msg;
    msg.header.stamp = ros_node->now();
    std::vector<double> joint_state_positions;
    joint_state_positions.reserve(controlled_joints.size());
    for (size_t i = 0; i < controlled_joints.size(); ++i) {
      joint_state_positions.push_back(
          convertToUrdfJointPosition(joint_state_names[i], real_q[i]));
    }

    msg.name = joint_state_names;
    msg.position = joint_state_positions;
    joint_state_pub->publish(msg);
  };

  publish_joint_states();
  std::cout << "       /joint_states publisher created with "
            << joint_state_names.size() << " joints, "
            << joint_state_visual_name_map.size()
            << " visual name remaps." << std::endl;

  // ==================================================================
  //  2. Switch to MIT (stand PD for warmup)
  // ==================================================================
  std::cout << "[2/5] Switching to MIT mode..." << std::endl;
  motor.disableMotor(controlled_joints);
  std::this_thread::sleep_for(200ms);

  std::vector<MotorModeEnum> modes(controlled_joints.size(), MODE_MIT);
  motor.setMotorMode(controlled_joints, modes);
  std::this_thread::sleep_for(200ms);
  motor.enableMotor(controlled_joints);
  std::this_thread::sleep_for(500ms);

  // ==================================================================
  //  3. Warmup: stand PD  (hold current → ramp → hold default)
  // ==================================================================
  std::cout << "[3/5] Warmup (stand PD): holding current → ramp → hold..."
            << std::endl;

  const std::vector<double> zero_vel_21(controlled_joints.size(), 0.0);
  const std::vector<double> zero_tau_21(controlled_joints.size(), 0.0);

  // --- hold current (1 s) ---
  std::cout << "       Hold current 1s..." << std::endl;
  for (int i = 0; i < kHoldCurrentSteps; ++i) {
    motor.setTargetMit(controlled_joints, real_q, zero_vel_21, zero_tau_21,
                       stand_kp, stand_kd);
    std::this_thread::sleep_for(kCycleTimeUs);
  }

  // --- ramp to default (8 s) ---
  std::cout << "       Ramp to default 8s..." << std::endl;
  std::vector<double> start_q = real_q;
  for (int step = 1; step <= kRampSteps; ++step) {
    double alpha = static_cast<double>(step) / kRampSteps;
    std::vector<double> tgt(controlled_joints.size(), 0.0);
    for (size_t i = 0; i < controlled_joints.size(); ++i) {
      tgt[i] = (1.0 - alpha) * start_q[i] + alpha * default_real_q[i];
    }
    motor.setTargetMit(controlled_joints, tgt, zero_vel_21, zero_tau_21,
                       stand_kp, stand_kd);
    if (step % 100 == 0) {
      std::cout << "         ramp step=" << step << " alpha=" << alpha
                << std::endl;
    }
    std::this_thread::sleep_for(kCycleTimeUs);
  }

  // --- hold default (2 s, still stand PD) ---
  std::cout << "       Hold default 2s..." << std::endl;
  for (int i = 0; i < kWarmupHoldSteps; ++i) {
    motor.setTargetMit(controlled_joints, default_real_q, zero_vel_21, zero_tau_21,
                       stand_kp, stand_kd);
    std::this_thread::sleep_for(kCycleTimeUs);
  }
  std::cout << "       Warmup complete." << std::endl;

  // ==================================================================
  //  4. Load ONNX + IMU
  // ==================================================================
  std::cout << "[4/5] Loading ONNX model: " << model_path << std::endl;
  OnnxPolicy policy(model_path);
  ObsBuilder obs_builder(policy.frameStack());

  std::cout << "       frame_stack=" << policy.frameStack()
            << "  input_dim=" << policy.inputDim()
            << "  output_dim=" << policy.outputDim()
            << std::endl;

  const std::string imu_topic = "/imu";
  std::cout << "[5/5] Setting up IMU subscriber..." << std::endl;
  std::cout << "       imu topic: " << imu_topic << std::endl;
  std::cout << "       publishers: "
            << ros_node->count_publishers(imu_topic) << std::endl;

  ImuSubscriber imu_sub(ros_node.get(), imu_topic);
  std::this_thread::sleep_for(100ms);
  std::cout << "       publishers (after 100ms): "
            << ros_node->count_publishers(imu_topic) << std::endl;

  {
    int wait = 0;
    while (!imu_sub.hasData() && wait < 150) {
      std::this_thread::sleep_for(20ms);
      wait++;
    }
    if (imu_sub.hasData()) {
      std::cout << "       *** IMU data received ***" << std::endl;
    } else {
      std::cout << "       WARNING: No IMU data." << std::endl;
    }
  }

  // ==================================================================
  //  5. Policy control loop (walk PD + ONNX action)
  // ==================================================================
  std::cout << "================================================" << std::endl;
  std::cout << "  POLICY phase: walk PD + ONNX action" << std::endl;
  std::cout << "  policy_alpha=" << kPolicyAlpha
            << "  action_clip_real=" << kActionClipReal
            << "  enable_policy_control="
            << (kEnablePolicyControl ? "true" : "false") << std::endl;
  std::cout << "================================================" << std::endl;

  std::vector<float>  last_applied_action(policy_joints.size(), 0.0f);
  std::vector<float>  last_inferred_action(policy_joints.size(), 0.0f);
  std::vector<double> prev_real_q = default_real_q;
  double phase_time = 0.0;
  int    step       = 0;
  bool   running    = true;
  std::string exit_reason = "normal_exit";

  while (running && rclcpp::ok()) {
    const auto loop_start = std::chrono::steady_clock::now();
    double loop_dt_ms = 0.0;
    double infer_dt_ms = 0.0;
    double last_cmd_age = 999.0;

    // --- read q ---
    int ret_q_loop = motor.getCurrentPosition(controlled_joints, real_q);
    if (ret_q_loop != 0) {
      exit_reason = "motor_read_error";
      std::cerr << "ERROR: getCurrentPosition ret=" << ret_q_loop
                << " step=" << step << std::endl;
      stop_accepting_arm_commands();
      motor.disableMotor(controlled_joints);
      break;
    }
    if (real_q.size() < controlled_joints.size()) {
      exit_reason = "incomplete_joint_read";
      std::cerr << "ERROR: incomplete joint reading. ret=" << ret_q_loop
                << " q_size=" << real_q.size()
                << " step=" << step << std::endl;
      stop_accepting_arm_commands();
      break;
    }

    publish_joint_states();

    // --- estimate dq ---
    std::vector<double> real_dq(controlled_joints.size(), 0.0);
    for (size_t i = 0; i < controlled_joints.size(); ++i) {
      real_dq[i] = (real_q[i] - prev_real_q[i]) / kDt;
    }
    prev_real_q = real_q;

    // --- policy coordinates ---
    std::vector<double> policy_q(policy_joints.size(), 0.0), policy_dq(policy_joints.size(), 0.0);
    for (size_t i = 0; i < policy_joints.size(); ++i) {
      policy_q[i]  = joint_direction[i] * real_q[i];
      policy_dq[i] = joint_direction[i] * real_dq[i];
    }

    // --- IMU ---
    double gx = 0, gy = 0, gz = 0;
    double roll = 0, pitch = 0, yaw = 0;
    double imu_age = 999.0;
    bool   imu_fresh = false;

    if (imu_sub.hasData()) {
      auto imu_msg = imu_sub.getLatestImu();
      gx = imu_msg.angular_velocity.x;
      gy = imu_msg.angular_velocity.y;
      gz = imu_msg.angular_velocity.z;
      imu_sub.getEuler(roll, pitch, yaw);

      auto now = ros_node->get_clock()->now();
      imu_age  = (now - imu_msg.header.stamp).seconds();
      imu_fresh = (imu_age < kMaxImuAgeSec);
    }

    // --- safety ---
    if (imu_sub.hasData() &&
        (std::abs(roll) > kMaxTiltRad || std::abs(pitch) > kMaxTiltRad)) {
      exit_reason = "tilt_limit";
      std::cerr << "SAFETY: excessive tilt! roll=" << roll
                << " pitch=" << pitch << std::endl;
      std::cerr << "DISABLE_CONTEXT reason=" << exit_reason
                << " step=" << step
                << " imu_age=" << imu_age
                << " roll=" << roll
                << " pitch=" << pitch
                << " yaw=" << yaw
                << " q_size=" << real_q.size()
                << std::endl;
      stop_accepting_arm_commands();
      motor.disableMotor(controlled_joints);
      break;
    }

    // --- read keyboard command ---
    double cur_cmd_vx   = 0.0;
    double cur_cmd_vy   = 0.0;
    double cur_cmd_dyaw = 0.0;

    {
      std::lock_guard<std::mutex> lock(cmd_mutex);
      double cmd_age = (ros_node->now() - last_cmd_time).seconds();
      last_cmd_age = cmd_age;
      if (cmd_age < 0.5) {
        cur_cmd_vx   = cmd_vx;
        cur_cmd_vy   = cmd_vy;
        cur_cmd_dyaw = cmd_dyaw;
      }
      // else: timeout -> all zeros (stop safely)
    }

    // --- static stand state machine ---
    bool cmd_is_zero = (std::abs(cur_cmd_vx)   < 1e-6 &&
                        std::abs(cur_cmd_vy)   < 1e-6 &&
                        std::abs(cur_cmd_dyaw) < 1e-6);

    // State transitions
    switch (stand_mode) {
      case StandMode::WALK:
        if (cmd_is_zero) {
          stand_mode = StandMode::ZERO_SETTLE;
          zero_cmd_elapsed = 0.0;
        }
        break;
      case StandMode::ZERO_SETTLE:
        if (!cmd_is_zero) {
          stand_mode = StandMode::WALK;
        } else {
          zero_cmd_elapsed += kDt;
          if (zero_cmd_elapsed >= kZeroSettleSec) {
            stand_mode = StandMode::STATIC_STAND;
            obs_builder.reset();  // flush history → all frames become static stand
          }
        }
        break;
      case StandMode::STATIC_STAND:
        if (!cmd_is_zero) {
          stand_mode = StandMode::WALK;
        }
        break;
    }

    // Determine obs parameters from current mode
    bool   use_static_stand = false;
    double obs_cmd_vx   = cur_cmd_vx;
    double obs_cmd_vy   = cur_cmd_vy;
    double obs_cmd_dyaw = cur_cmd_dyaw;
    double obs_static_stand = 0.0;

    switch (stand_mode) {
      case StandMode::WALK:
        obs_cmd_dyaw += kDyawBias;  // dyaw bias only in normal walk
        break;
      case StandMode::ZERO_SETTLE:
        // cmd already zero from keyboard; NO dyaw bias during settle
        break;
      case StandMode::STATIC_STAND:
        use_static_stand = true;
        obs_static_stand = 1.0;
        obs_cmd_vx   = 0.0;
        obs_cmd_vy   = 0.0;
        obs_cmd_dyaw = 0.0;
        break;
    }

    // --- ONNX inference ---
    bool inferred = false;
    std::vector<float> action(policy_joints.size(), 0.0f);
    std::vector<float> obs_input, single_obs;

    if (imu_fresh) {
      obs_input = obs_builder.buildObs(
          phase_time,
          obs_cmd_vx, obs_cmd_vy, obs_cmd_dyaw, obs_static_stand,
          policy_q, walk_default_policy_q, policy_dq,
          last_applied_action,
          gx, gy, gz, roll, pitch, yaw,
          use_static_stand);

      single_obs = obs_builder.buildSingleFrame(
          phase_time,
          obs_cmd_vx, obs_cmd_vy, obs_cmd_dyaw, obs_static_stand,
          policy_q, walk_default_policy_q, policy_dq,
          last_applied_action,
          gx, gy, gz, roll, pitch, yaw,
          use_static_stand);

      for (auto & v : obs_input) {
        v = std::clamp(v, -static_cast<float>(kObsClip),
                        static_cast<float>(kObsClip));
      }

      try {
        const auto infer_start = std::chrono::steady_clock::now();
        action = policy.infer(obs_input);
        infer_dt_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - infer_start).count();
        inferred = true;
      } catch (const std::exception & e) {
        std::cerr << "ONNX inference error: " << e.what() << std::endl;
      }
    }

    // --- NaN/Inf check ---
    if (inferred) {
      for (size_t i = 0; i < action.size(); ++i) {
        if (!std::isfinite(action[i])) {
          exit_reason = "action_nan_inf";
          std::cerr << "SAFETY: NaN/Inf in action[" << i << "]" << std::endl;
          std::cerr << "DISABLE_CONTEXT reason=" << exit_reason
                    << " step=" << step
                    << " action_index=" << i
                    << " imu_age=" << imu_age
                    << " roll=" << roll
                    << " pitch=" << pitch
                    << " yaw=" << yaw
                    << " cmd_age=" << last_cmd_age
                    << " infer_dt_ms=" << infer_dt_ms
                    << std::endl;
          stop_accepting_arm_commands();
          motor.disableMotor(controlled_joints);
          running = false;
          break;
        }
      }
      if (!running) break;
    }

    // --- compute motor targets ---
    std::vector<double> target_pos_21 = default_real_q;  // fallback

    if (inferred) {
      // 1. Clip raw action to real limits
      std::vector<float> clipped = action;
      for (auto & v : clipped) {
        v = std::clamp(v, -static_cast<float>(kActionClipReal),
                        static_cast<float>(kActionClipReal));
      }

      last_inferred_action = action;       // raw (for printing)
      if (kEnablePolicyControl) {
        last_applied_action = clipped;     // clipped → feeds back into obs
      }

      // 2. Real target from action
      //    policy_target[i] = walk_default_policy_q[i] + clipped[i] * action_scale
      //    real_target[i]   = joint_direction[i] * policy_target[i]
      //    target_pos[i]    = walk_default_real_q[i] +
      //        policy_alpha * (real_target[i] - walk_default_real_q[i])
      for (size_t i = 0; i < policy_joints.size(); ++i) {
        double policy_target =
            walk_default_policy_q[i] + clipped[i] * kActionScale;
        double real_target =
            joint_direction[i] * policy_target;
        target_pos_21[i] =
            walk_default_real_q[i] +
            kPolicyAlpha * (real_target - walk_default_real_q[i]);
      }
      target_pos_21[torso_index] = walk_default_real_q[torso_index];  // torso_yaw fixed default
    }

    // --- arm command timeout + smoothing ---
    std::vector<double> local_arm_target = arm_default_q;
    double arm_cmd_age = 999.0;
    {
      std::lock_guard<std::mutex> lock(arm_mutex);
      if (arm_accepting_cmd && arm_cmd_received) {
        arm_cmd_age = (ros_node->now() - last_arm_cmd_time).seconds();
        if (arm_cmd_age <= kArmCmdTimeoutSec) {
          local_arm_target = arm_cmd_target;
          arm_timeout_reported = false;
        } else {
          if (!arm_timeout_reported) {
            RCLCPP_WARN(ros_node->get_logger(),
                        "/arm_cmd timeout %.3fs > %.3fs; returning arms to defaults.",
                        arm_cmd_age, kArmCmdTimeoutSec);
            arm_timeout_reported = true;
          }
        }
      }
    }

    const double max_arm_delta = kArmMaxSpeedRadPerSec * kDt;
    for (size_t i = 0; i < arm_joints.size(); ++i) {
      const double delta = local_arm_target[i] - arm_cmd_filtered[i];
      arm_cmd_filtered[i] += std::clamp(delta, -max_arm_delta, max_arm_delta);
      target_pos_21[arm_controlled_indices[i]] = arm_cmd_filtered[i];
    }
    target_pos_21[torso_index] = walk_default_real_q[torso_index];

    // --- send motor command (walk PD during policy phase) ---
    if (!imu_fresh) {
      // IMU stale → disable motors and exit, do NOT hold with walk PD
      exit_reason = "imu_stale";
      std::cerr << "SAFETY: IMU stale (age=" << imu_age
                << "s), disabling motors." << std::endl;
      std::cerr << "DISABLE_CONTEXT reason=" << exit_reason
                << " step=" << step
                << " imu_age=" << imu_age
                << " has_imu=" << (imu_sub.hasData() ? "true" : "false")
                << " roll=" << roll
                << " pitch=" << pitch
                << " yaw=" << yaw
                << " cmd_age=" << last_cmd_age
                << " inferred=" << (inferred ? "true" : "false")
                << " infer_dt_ms=" << infer_dt_ms
                << " q_size=" << real_q.size()
                << std::endl;
      stop_accepting_arm_commands();
      motor.disableMotor(controlled_joints);
      break;
    }

    int ret_set_target = motor.setTargetMit(controlled_joints, target_pos_21, zero_vel_21, zero_tau_21,
                                            walk_kp, walk_kd);
    if (ret_set_target != 0) {
      std::cerr << "WARN: setTargetMit ret=" << ret_set_target
                << " step=" << step
                << " imu_age=" << imu_age
                << " roll=" << roll
                << " pitch=" << pitch
                << std::endl;
    }

    // --- periodic print ---
    if (step % 100 == 0) {
      std::cout << std::fixed << std::setprecision(4);

      float obs_min = 0, obs_max = 0;
      if (inferred) vecMinMax(single_obs, obs_min, obs_max);

      float act_min = 0, act_max = 0;
      if (inferred) vecMinMax(action, act_min, act_max);

      double tgt_min = 0, tgt_max = 0;
      vecMinMax(target_pos_21, tgt_min, tgt_max);

      std::cout << "[" << standModeName(stand_mode)
                << "] step=" << step
                << " | imu=" << (imu_fresh ? "OK" : "STALE")
                << " age=" << imu_age << "s"
                << " | obs=[" << (inferred ? std::to_string(obs_min) : "-")
                << "," << (inferred ? std::to_string(obs_max) : "-")
                << "] act=[" << (inferred ? std::to_string(act_min) : "-")
                << "," << (inferred ? std::to_string(act_max) : "-")
                << "] tgt=[" << tgt_min << "," << tgt_max
                << "]" << std::endl;

      std::cout << "  cmd vx=" << obs_cmd_vx
                << " vy=" << obs_cmd_vy
                << " dyaw=" << obs_cmd_dyaw
                << " stand=" << obs_static_stand
                << " | settle_t=" << zero_cmd_elapsed << "s"
                << std::endl;

	      std::cout << "  rpy=" << roll << "," << pitch << "," << yaw
	                << " | gyro=" << gx << "," << gy << "," << gz
	                << " | policy_alpha=" << kPolicyAlpha
	                << std::endl;

      loop_dt_ms =
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - loop_start).count();
      std::cout << "  timing loop_dt_ms=" << loop_dt_ms
                << " infer_dt_ms=" << infer_dt_ms
                << " cmd_age=" << last_cmd_age
                << " ret_q=" << ret_q_loop
                << " ret_set=" << ret_set_target
                << std::endl;

      if (inferred) {
        std::cout << "  act[0:3]=" << action[0] << "," << action[1]
                  << "," << action[2]
                  << " | tgt[0:3]=" << target_pos_21[0] << ","
                  << target_pos_21[1] << "," << target_pos_21[2]
                  << std::endl;
	    }

    loop_dt_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - loop_start).count();
    if (loop_dt_ms > 20.0) {
      std::cerr << "WARN: slow policy loop step=" << step
                << " loop_dt_ms=" << loop_dt_ms
                << " infer_dt_ms=" << infer_dt_ms
                << " imu_age=" << imu_age
                << " cmd_age=" << last_cmd_age
                << std::endl;
    }
    }

    // --- advance phase ---
    phase_time += kDt;
    if (phase_time >= ObsBuilder::kCycleTime) {
      phase_time -= ObsBuilder::kCycleTime;
    }

    step++;
    std::this_thread::sleep_for(kCycleTimeUs);
  }

  // ==================================================================
  //  6. Clean-up
  // ==================================================================
  if (!rclcpp::ok() && exit_reason == "normal_exit") {
    exit_reason = "rclcpp_not_ok_or_sigint";
  }
  std::cout << "Disabling motors... reason=" << exit_reason
            << " final_step=" << step << std::endl;
  motor.disableMotor(controlled_joints);
  std::this_thread::sleep_for(300ms);

  std::cout << "================================================" << std::endl;
  std::cout << "  Policy node finished." << std::endl;
  std::cout << "================================================" << std::endl;

  rclcpp::shutdown();
  return 0;
}
