/*
 * @Description: IMU subscriber module - subscribes to /imu and provides
 *               quaternion-to-euler conversion utilities.
 * @Version: V1.0
 * @Date: 2025-12-08
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#ifndef LENS110_RL_CONTROLLER__IMU__IMU_SUBSCRIBER_HPP_
#define LENS110_RL_CONTROLLER__IMU__IMU_SUBSCRIBER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <mutex>
#include <string>

namespace lens110_rl_controller {

class ImuSubscriber {
public:
  /// Constructor: subscribes to @p topic_name (default "/imu").
  explicit ImuSubscriber(rclcpp::Node *node,
                         const std::string &topic_name = "/imu");

  /// Returns true once the first IMU message has been received.
  bool hasData() const;

  /// Copy of the latest gyro reading [rad/s].
  void getGyro(double &gx, double &gy, double &gz) const;

  /// Copy of the latest linear acceleration [m/s^2].
  void getAccel(double &ax, double &ay, double &az) const;

  /// Orientation quaternion (x, y, z, w) as published.
  void getQuaternion(double &qx, double &qy, double &qz, double &qw) const;

  /// Euler angles [rad] computed from the stored quaternion.
  void getEuler(double &roll, double &pitch, double &yaw) const;

  /// Direct access to the latest IMU message (thread-safe copy).
  sensor_msgs::msg::Imu getLatestImu() const;

private:
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;

  mutable std::mutex mutex_;
  sensor_msgs::msg::Imu latest_imu_;
  bool has_data_{false};
};

} // namespace lens110_rl_controller

#endif // LENS110_RL_CONTROLLER__IMU__IMU_SUBSCRIBER_HPP_
