/*
 * @Description: imu yis320 communicator
 * @Version: V1.0
 * @Author: zw_1520@163.com
 * @Date: 2025-12-02 15:51:14
 * @LastEditors: zw_1520@163.com
 * @LastEditTime: 2025-12-03 09:18:27
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#ifndef __ROBOT_GRIPPER_COMMUNICATOR_H__
#define __ROBOT_GRIPPER_COMMUNICATOR_H__

#include <arpa/inet.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <iostream>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <thread>
#include <vector>

#include "serial_communication.h"

using namespace std;

extern rclcpp::Node::SharedPtr g_node_ptr;

class ImuYis320Communicator : public rclcpp::Node {
public:
  ImuYis320Communicator() {
    serial_communication_ptr = new SerailCommunication();
    serial_communication_ptr->init();
  }

private:
  SerailCommunication *serial_communication_ptr;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr
      forsen_sensor_publisher_;

public:
  void handleResponse(const unsigned char *buffer, int msg_len);
  void receiveMessage();
  void sendMessage(unsigned char *message, int len);
  uint8_t checkSum(const uint8_t *data, size_t length);
};

#endif