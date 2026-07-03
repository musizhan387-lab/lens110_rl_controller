/*
 * @Description:  yis320 imu controller
 * @Version: V1.0
 * @Author: zw_1520@163.com
 * @Date: 2025-12-02 15:51:14
 * @LastEditors: zw_1520@163.com
 * @LastEditTime: 2025-12-08 16:07:42
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#include "yis320_controller.h"

#include <cmath>
#include <cstdint>
#include <iostream>

std::mutex mtx;
std::mutex msg_queue_mtx;

ImuYis320Node::ImuYis320Node() : Node("robot_sensors") {
  // Inits imu data buffer
  memset(imu_data_buffer_, 0, sizeof(imu_data_buffer_));
  imu_data_buffer_index_ = 0;

  // Gets parameter value
  this->declare_parameter<std::string>("serial_port", "default_value");
  this->get_parameter("serial_port", serial_port_);
  RCLCPP_INFO(this->get_logger(),
              "Get robot gripper control serial port value: %s",
              serial_port_.c_str());

  // Checks if the parameter is set
  if (serial_port_ == "default_value") {
    RCLCPP_ERROR(this->get_logger(), "Parameter serial port is not set.");
    return;
  }

  // Inits imu publisher
  imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu", 10);

  // Inits serial connection
  serial_communication_ptr_ = new SerailCommunication();
  RCLCPP_INFO(this->get_logger(), "Init serial port: %s.",
              serial_port_.c_str());
  serial_communication_ptr_->init(serial_port_, 8, 8, 1, 0);
  m_communication_ptr_ = serial_communication_ptr_;
  m_communication_proxy_ = new CommunicationProxy(m_communication_ptr_);

  // Creates receive serial message thread
  std::thread receive_serial_message_thread(
      &ImuYis320Node::receiveSerialMessage, this);
  receive_serial_message_thread.detach();
}

/**
 * @description: process response message
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
void ImuYis320Node::handleResponse(unsigned char *buffer, int msg_len) {
  // Checks if the message length is correct
  if (msg_len <= 0 || msg_len > 67) {
    return;
  }
  // RCLCPP_INFO(this->get_logger(), "Receive msg len: %d, msg: ", msg_len);
  //  for (int i = 0; i < msg_len; i++) {
  //    RCLCPP_INFO(this->get_logger(), "%02x", buffer[i]);
  //  }
  //  Checks msg header and store data to buffer
  if (buffer[0] == 0x59 && buffer[1] == 0x53) {
    // Copies data to imu data buffer
    imu_data_buffer_index_ = 0;
    memset(imu_data_buffer_, 0, sizeof(imu_data_buffer_));
    memcpy(imu_data_buffer_ + imu_data_buffer_index_, buffer,
           msg_len * sizeof(char));
    imu_data_buffer_index_ = imu_data_buffer_index_ + msg_len;
  } else if (buffer[0] != 0x59 || buffer[1] != 0x53) {
    if (imu_data_buffer_index_ > 0 && imu_data_buffer_index_ < 67) {
      // Copies data to imu data buffer
      memcpy(imu_data_buffer_ + imu_data_buffer_index_, buffer,
             msg_len * sizeof(char));
      imu_data_buffer_index_ = imu_data_buffer_index_ + msg_len;
    }
  }

  // RCLCPP_INFO(this->get_logger(), "imu_data_buffer_index_: %d.",
  //             imu_data_buffer_index_);

  if (imu_data_buffer_index_ == 67) {
    imuYis320DataProcess(imu_data_buffer_, 67);
  } else if (imu_data_buffer_index_ > 67) {
    // Resets imu data buffer index
    imu_data_buffer_index_ = 0;
    memset(imu_data_buffer_, 0, sizeof(imu_data_buffer_));
  } else {
    return;
  }
}

/**
 * @description: receive serial message
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
void ImuYis320Node::receiveSerialMessage() {
  unsigned char buffer[BUFFER_SIZE] = {0};

  while (true) {
    std::vector<unsigned char> msg = m_communication_proxy_->getRspData();
    if (msg.empty()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }
    RCLCPP_INFO(this->get_logger(), "Receive message lens: %d", msg.size());
    // for (size_t i = 0; i < msg.size(); i++) {
    //   RCLCPP_INFO(this->get_logger(), "Data: %02x", msg[i]);
    // }
    memcpy(buffer, msg.data(), msg.size() * sizeof(char));

    if (msg.size() > 0) {
      handleResponse(buffer, msg.size());
    }
  }
}

/**
 * @description: send serial message
 * @param {unsigned char*} message
 * @param {int} len
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
void ImuYis320Node::sendSerialMessage(unsigned char *message, int len) {
  for (int i = 0; i < len; i++) {
    RCLCPP_INFO(this->get_logger(), "Send message: %02x", message[i]);
  }
  m_communication_proxy_->sendMessage(message, len);
  return;
}

/**
 * @description: check sum
 * @param {uint8_t*} data
 * @param {size_t} length
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
uint8_t ImuYis320Node::checkSum(const uint8_t *data, size_t length) {
  uint16_t sum = 0;

  // Calculates the sum of all bytes
  for (size_t i = 0; i < length; i++) {
    sum += data[i];
  }

  // Keeps only the lowest 8 bits of the result
  return static_cast<uint8_t>(sum & 0xFF);
}

void ImuYis320Node::imuYis320DataProcess(unsigned char *buffer, int msg_len) {
  protocol_info_t g_output_info = {0};
  {
    int ret = analysis_data(buffer, msg_len, &g_output_info);
    // RCLCPP_INFO(this->get_logger(),
    //             "imuYis320DataProcess analysis_data, len: %d, ret: %d",
    //             msg_len, ret);
    if (data_len_err == ret) {
      RCLCPP_ERROR(this->get_logger(), "imuYis320DataProcess error: %d", ret);
    } else if (analysis_ok == ret) {
      output_data_header_t *header = (output_data_header_t *)(buffer);
      if (analysis_ok == ret) {
        sensor_msgs::msg::Imu imu_data;
        imu_data.header.stamp = this->get_clock()->now();
        imu_data.orientation.x = g_output_info.attitude.quaternion_data1;
        imu_data.orientation.y = g_output_info.attitude.quaternion_data2;
        imu_data.orientation.z = g_output_info.attitude.quaternion_data3;
        imu_data.orientation.w = g_output_info.attitude.quaternion_data0;
        imu_data.angular_velocity.x =
            g_output_info.angle_rate.x / 180.0 * M_PI; // 转换为弧度
        imu_data.angular_velocity.y =
            g_output_info.angle_rate.y / 180.0 * M_PI; // 转换为弧度
        imu_data.angular_velocity.z =
            g_output_info.angle_rate.z / 180.0 * M_PI; // 转换为弧度
        imu_publisher_->publish(imu_data);
      }

    } else {
      RCLCPP_ERROR(this->get_logger(), "Error: %d", ret);
    }
  }
}
