/*
 * @Description: IMU subscriber implementation.
 * @Version: V1.2
 * @Date: 2025-12-08
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#include "lens110_rl_controller/imu/imu_subscriber.hpp"

#include <cmath>
#include <iostream>

namespace lens110_rl_controller {

ImuSubscriber::ImuSubscriber(rclcpp::Node *node,
                             const std::string &topic_name) {
  // Match the publisher QoS: RELIABLE, VOLATILE, KeepLast(10)
  rclcpp::QoS qos(rclcpp::KeepLast(10));
  qos.reliable();
  qos.durability_volatile();

  subscription_ = node->create_subscription<sensor_msgs::msg::Imu>(
      topic_name,
      qos,
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) { imuCallback(msg); });

  std::cout << "[ImuSubscriber] subscribed to: " << topic_name
            << "  (RELIABLE QoS)" << std::endl;
}

bool ImuSubscriber::hasData() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return has_data_;
}

void ImuSubscriber::getGyro(double &gx, double &gy, double &gz) const {
  std::lock_guard<std::mutex> lock(mutex_);
  gx = latest_imu_.angular_velocity.x;
  gy = latest_imu_.angular_velocity.y;
  gz = latest_imu_.angular_velocity.z;
}

void ImuSubscriber::getAccel(double &ax, double &ay, double &az) const {
  std::lock_guard<std::mutex> lock(mutex_);
  ax = latest_imu_.linear_acceleration.x;
  ay = latest_imu_.linear_acceleration.y;
  az = latest_imu_.linear_acceleration.z;
}

void ImuSubscriber::getQuaternion(double &qx, double &qy, double &qz,
                                  double &qw) const {
  std::lock_guard<std::mutex> lock(mutex_);
  qx = latest_imu_.orientation.x;
  qy = latest_imu_.orientation.y;
  qz = latest_imu_.orientation.z;
  qw = latest_imu_.orientation.w;
}

void ImuSubscriber::getEuler(double &roll, double &pitch, double &yaw) const {
  double qx, qy, qz, qw;
  getQuaternion(qx, qy, qz, qw);

  // Roll (x-axis rotation)
  double sinr_cosp = 2.0 * (qw * qx + qy * qz);
  double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
  roll = std::atan2(sinr_cosp, cosr_cosp);

  // Pitch (y-axis rotation)
  double sinp = 2.0 * (qw * qy - qz * qx);
  if (std::abs(sinp) >= 1.0) {
    pitch = std::copysign(M_PI / 2.0, sinp);
  } else {
    pitch = std::asin(sinp);
  }

  // Yaw (z-axis rotation)
  double siny_cosp = 2.0 * (qw * qz + qx * qy);
  double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
  yaw = std::atan2(siny_cosp, cosy_cosp);
}

sensor_msgs::msg::Imu ImuSubscriber::getLatestImu() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_imu_;
}

void ImuSubscriber::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
  static bool first_call = true;
  if (first_call) {
    std::cout << "*** IMU callback triggered ***" << std::endl;
    std::cout << "  frame_id: " << msg->header.frame_id << std::endl;
    std::cout << "  stamp.sec: " << msg->header.stamp.sec << std::endl;
    std::cout << "  angular_velocity.x: " << msg->angular_velocity.x << std::endl;
    std::cout << "  orientation.w: " << msg->orientation.w << std::endl;
    first_call = false;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  latest_imu_ = *msg;
  has_data_ = true;
}

} // namespace lens110_rl_controller
