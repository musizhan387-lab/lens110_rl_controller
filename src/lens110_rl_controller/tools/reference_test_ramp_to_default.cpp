#include <iostream>
#include <iomanip>
#include <string>
#include <vector>
#include <chrono>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "actuator_controller.h"
#include "motor_mode_enum.h"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    std::cout << "lens110 ramp to default pose test start" << std::endl;

    std::string params_file = "src/lens110_motor_test/config/actuator_params_config.json";
    std::string config_file = "src/lens110_motor_test/config/actuator_config.json";
    std::string ethercat_device = "enp3s0";

    std::vector<std::string> leg_joints = {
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

    ActuatorController::loadActuatorParamsConfig(params_file);

    ActuatorController controller;

    bool ok = controller.initCanIdAndEthercatRelation(
        ethercat_device,
        config_file,
        500
    );

    if (!ok) {
        std::cout << "init failed" << std::endl;
        rclcpp::shutdown();
        return -1;
    }

    std::cout << "init success" << std::endl;

    std::vector<double> q;
    int ret_q = controller.getCurrentPosition(leg_joints, q);

    if (ret_q != 0 || q.size() < leg_joints.size()) {
        std::cout << "failed to read current q, ret_q=" << ret_q
                  << ", q.size()=" << q.size() << std::endl;
        rclcpp::shutdown();
        return -1;
    }

    std::cout << "current q:" << std::endl;
    std::cout << std::fixed << std::setprecision(6);
    for (size_t i = 0; i < leg_joints.size(); ++i) {
        std::cout << leg_joints[i] << " q=" << q[i] << std::endl;
    }

    std::vector<MotorModeEnum> modes(leg_joints.size(), MODE_MIT);

    std::cout << "disable motors before setting mode..." << std::endl;
    controller.disableMotor(leg_joints);

    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    std::cout << "set motor mode to MODE_MIT..." << std::endl;
    controller.setMotorMode(leg_joints, modes);

    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    std::cout << "enable motors..." << std::endl;
    controller.enableMotor(leg_joints);

    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    std::cout << "start holding current pose for 5 seconds..." << std::endl;

    const double target_tau = 0.0;
    std::vector<double> default_policy_q = {
        -0.14, -0.01, -0.10,  0.36,  0.29,  0.29,
        -0.14,  0.01,  0.10,  0.36,  0.29,  0.29
    };

    std::vector<double> joint_direction = {
        1.0,  1.0, -1.0, -1.0,  1.0, -1.0,
        -1.0,  1.0, -1.0,  1.0, -1.0,  1.0
    };

    std::vector<double> default_real_q = q;

    for (size_t i = 0; i < 12; ++i) {
        default_real_q[i] = joint_direction[i] * default_policy_q[i];// 前 12 个腿部关节插值到策略默认站姿
    }
    default_real_q[12] = 0.0;// 第 13 个是 torso_yaw_joint，让它回到 0

    const int target_hz = 100;
    const int hold_current_sec = 1;
    const int ramp_sec = 8;
    const int hold_default_sec = 20;

    const int hold_current_steps = target_hz * hold_current_sec;
    const int ramp_steps = target_hz * ramp_sec;
    const int hold_default_steps = target_hz * hold_default_sec;

    std::vector<double> dq;
    std::vector<double> tau;

    std::vector<double> start_q = q;
    std::vector<double> target_pos = q;
    std::vector<double> target_vel(leg_joints.size(), 0.0);
    std::vector<double> target_tau_vec(leg_joints.size(), target_tau);
    std::vector<double> kp_vec = {
        400.0, 500.0, 300.0, 400.0, 100.0, 100.0,
        400.0, 500.0, 300.0, 400.0, 100.0, 100.0,

        100.0
    };

    std::vector<double> kd_vec = {
        5.0, 5.0, 5.0, 5.0, 5.0, 5.0,
        5.0, 5.0, 5.0, 5.0, 5.0, 5.0,

        5.0
    };

    std::cout << "hold current pose for 1 second..." << std::endl;

    for (int step = 0; step < hold_current_steps; ++step) {
        controller.setTargetMit(
            leg_joints,
            target_pos,
            target_vel,
            target_tau_vec,
            kp_vec,
            kd_vec
        );

        std::this_thread::sleep_for(std::chrono::microseconds(1000000 / target_hz));
    }

    std::cout << "ramp to default pose for 10 seconds..." << std::endl;

    for (int step = 0; step < ramp_steps; ++step) {
        double alpha = static_cast<double>(step + 1) / static_cast<double>(ramp_steps);

        for (size_t i = 0; i < leg_joints.size(); ++i) {
            target_pos[i] = (1.0 - alpha) * start_q[i] + alpha * default_real_q[i];
        }

        int ret_cmd = controller.setTargetMit(
            leg_joints,
            target_pos,
            target_vel,
            target_tau_vec,
            kp_vec,
            kd_vec
        );

        if (ret_cmd != 0) {
            std::cout << "[WARN] setTargetMit ret=" << ret_cmd << std::endl;
        }

        if (step % 100 == 0) {
            controller.getCurrentPosition(leg_joints, q);

            std::cout << "ramp step=" << step
                    << " alpha=" << alpha
                    << " left_hip_pitch q=" << (q.size() > 0 ? q[0] : 0.0)
                    << " target=" << target_pos[0]
                    << " | right_hip_pitch q=" << (q.size() > 6 ? q[6] : 0.0)
                    << " target=" << target_pos[6]
                    << std::endl;
        }

        std::this_thread::sleep_for(std::chrono::microseconds(1000000 / target_hz));
    }

    std::cout << "hold default pose for 20 seconds..." << std::endl;

    target_pos = default_real_q;

    for (int step = 0; step < hold_default_steps; ++step) {
        controller.setTargetMit(
            leg_joints,
            target_pos,
            target_vel,
            target_tau_vec,
            kp_vec,
            kd_vec
        );

        if (step % 100 == 0) {
            controller.getCurrentPosition(leg_joints, q);

            std::cout << "hold default step=" << step
                    << " left_hip_pitch q=" << (q.size() > 0 ? q[0] : 0.0)
                    << " target=" << target_pos[0]
                    << " | right_hip_pitch q=" << (q.size() > 6 ? q[6] : 0.0)
                    << " target=" << target_pos[6]
                    << std::endl;
        }

        std::this_thread::sleep_for(std::chrono::microseconds(1000000 / target_hz));
    }

    std::cout << "hold finished, disable motors..." << std::endl;
    controller.disableMotor(leg_joints);

    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    std::cout << "test finished" << std::endl;

    rclcpp::shutdown();
    return 0;
}
