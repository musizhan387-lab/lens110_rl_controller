/*
 * @Description: IMU debug node — subscribes to /imu and prints gyro + RPY at 5 Hz.
 * @Version: V1.0
 * @Date: 2025-12-08
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#include <chrono>
#include <cstdio>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "lens110_rl_controller/imu/imu_subscriber.hpp"

using namespace std::chrono_literals;

class ImuDebugNode : public rclcpp::Node {
public:
  ImuDebugNode()
  : Node("imu_debug_node")
  {
    // Declare parameter
    this->declare_parameter<std::string>("topic_name", "/imu");
    std::string topic_name;
    this->get_parameter("topic_name", topic_name);

    RCLCPP_INFO(this->get_logger(),
                "IMU debug node starting, subscribing to: %s", topic_name.c_str());

    // Create subscriber wrapper
    imu_sub_ = std::make_unique<lens110_rl_controller::ImuSubscriber>(this, topic_name);

    // 5 Hz timer (0.2 s)
    timer_ = this->create_wall_timer(200ms, [this]() { timerCallback(); });
  }

private:
  void timerCallback()
  {
    if (!imu_sub_->hasData()) {
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "Waiting for IMU data...");
      return;
    }

    double gx, gy, gz;
    double roll, pitch, yaw;

    imu_sub_->getGyro(gx, gy, gz);
    imu_sub_->getEuler(roll, pitch, yaw);

    // Print: gyro_x gyro_y gyro_z roll pitch yaw (all in rad or rad/s)
    printf("gyro_x:%.4f gyro_y:%.4f gyro_z:%.4f roll:%.4f pitch:%.4f yaw:%.4f\n",
           gx, gy, gz, roll, pitch, yaw);
    fflush(stdout);
  }

  std::unique_ptr<lens110_rl_controller::ImuSubscriber> imu_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ImuDebugNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
