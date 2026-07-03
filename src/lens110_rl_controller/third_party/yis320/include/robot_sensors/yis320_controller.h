/*
 * @Description: imu yis320 node
 * @Version: V1.0
 * @Author: zw_1520@163.com
 * @Date: 2025-12-02 15:51:14
 * @LastEditors: zw_1520@163.com
 * @LastEditTime: 2025-12-08 15:20:17
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#ifndef __ROBOT_GRIPPER_CONTROLLER_H__
#define __ROBOT_GRIPPER_CONTROLLER_H__
#include <arpa/inet.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>

#include "analysis_data.h"
#include "communication_proxy.h"
#include "serial_communication.h"

#define PI (3.14159265358979323846)

using namespace std;

#pragma pack(1)

using namespace std::chrono_literals;
using std::placeholders::_1;

class ImuYis320Node : public rclcpp::Node {
public:
  ImuYis320Node();
  ~ImuYis320Node() {}

private:
  // Receives serial message
  void receiveSerialMessage();

  // Sends serial message
  void sendSerialMessage(unsigned char *message, int len);

  // Processes response message
  void handleResponse(unsigned char *buffer, int msg_len);

  // Receives message
  void receiveMessage();

  // Sends message
  void sendMessage(unsigned char *message, int len);

  // Checks sum
  uint8_t checkSum(const uint8_t *data, size_t length);

  // Processes imu yis320 data
  void imuYis320DataProcess(unsigned char *buffer, int msg_len);

private:
  // Defines gripper communication proxy
  CommunicationBase *m_communication_ptr_;
  CommunicationProxy *m_communication_proxy_;
  SerailCommunication *serial_communication_ptr_;

  // Defines robot gripper control information
  std::string serial_port_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;

  // Defines imu data buffer
  unsigned char imu_data_buffer_[128];
  // Defines imu data buffer index
  int imu_data_buffer_index_;
};

#endif