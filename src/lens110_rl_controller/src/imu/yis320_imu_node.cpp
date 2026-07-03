/*
 * @Description: YIS320 IMU ROS2 node — publishes sensor_msgs/msg/Imu
 * @Version: V1.0
 * @Date: 2025-12-08
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

#include "analysis_data.h"
#include "communication_proxy.h"
#include "serial_communication.h"

class Yis320ImuNode : public rclcpp::Node {
public:
  Yis320ImuNode()
  : Node("yis320_imu_node")
  {
    // --- Declare parameters ---
    this->declare_parameter<std::string>("serial_port", "/dev/ttyACM0");
    this->declare_parameter<std::string>("topic_name", "/imu");
    this->declare_parameter<std::string>("frame_id", "imu_link");

    this->get_parameter("serial_port", serial_port_);
    this->get_parameter("topic_name", topic_name_);
    this->get_parameter("frame_id", frame_id_);

    RCLCPP_INFO(this->get_logger(),
                "YIS320 IMU node starting: serial_port=%s, topic=%s, frame_id=%s",
                serial_port_.c_str(), topic_name_.c_str(), frame_id_.c_str());

    // --- Create publisher ---
    imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(topic_name_, 10);

    // --- Init IMU data buffer ---
    memset(imu_data_buffer_, 0, sizeof(imu_data_buffer_));
    imu_data_buffer_index_ = 0;

    // --- Init serial communication ---
    serial_communication_ptr_ = new SerailCommunication();
    if (!serial_communication_ptr_->init(serial_port_, 8, 8, 1, 0)) {
      RCLCPP_ERROR(this->get_logger(),
                   "Failed to initialize serial port: %s", serial_port_.c_str());
      return;
    }

    m_communication_ptr_ = serial_communication_ptr_;
    m_communication_proxy_ = new CommunicationProxy(m_communication_ptr_);

    // --- Start receive thread ---
    std::thread receive_thread(&Yis320ImuNode::receiveSerialMessage, this);
    receive_thread.detach();

    RCLCPP_INFO(this->get_logger(), "YIS320 IMU node initialized successfully.");
  }

  ~Yis320ImuNode() override = default;

private:
  // ====================================================================
  //  Serial receive loop (runs in a dedicated thread)
  // ====================================================================
  void receiveSerialMessage()
  {
    unsigned char buffer[BUFFER_SIZE] = {0};

    while (rclcpp::ok()) {
      std::vector<unsigned char> msg = m_communication_proxy_->getRspData();
      if (msg.empty()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }

      memcpy(buffer, msg.data(), msg.size() * sizeof(char));

      if (msg.size() > 0) {
        handleResponse(buffer, static_cast<int>(msg.size()));
      }
    }
  }

  // ====================================================================
  //  Protocol frame assembly: buffers partial messages up to 67 bytes,
  //  then dispatches to the data parser.
  // ====================================================================
  void handleResponse(unsigned char * buffer, int msg_len)
  {
    if (msg_len <= 0 || msg_len > 67) {
      return;
    }

    // Check for 0x59 0x53 header
    if (buffer[0] == 0x59 && buffer[1] == 0x53) {
      // Start of a new frame — reset buffer
      imu_data_buffer_index_ = 0;
      memset(imu_data_buffer_, 0, sizeof(imu_data_buffer_));
      memcpy(imu_data_buffer_ + imu_data_buffer_index_, buffer,
             msg_len * sizeof(char));
      imu_data_buffer_index_ += msg_len;
    } else if (buffer[0] != 0x59 || buffer[1] != 0x53) {
      // Continuation of current frame
      if (imu_data_buffer_index_ > 0 && imu_data_buffer_index_ < 67) {
        memcpy(imu_data_buffer_ + imu_data_buffer_index_, buffer,
               msg_len * sizeof(char));
        imu_data_buffer_index_ += msg_len;
      }
    }

    if (imu_data_buffer_index_ == 67) {
      imuYis320DataProcess(imu_data_buffer_, 67);
    } else if (imu_data_buffer_index_ > 67) {
      // Overflow — reset
      imu_data_buffer_index_ = 0;
      memset(imu_data_buffer_, 0, sizeof(imu_data_buffer_));
    }
  }

  // ====================================================================
  //  Parse one complete 67-byte IMU frame and publish an Imu message
  // ====================================================================
  void imuYis320DataProcess(unsigned char * buffer, int msg_len)
  {
    protocol_info_t g_output_info = {0};

    int ret = analysis_data(buffer, msg_len, &g_output_info);

    if (ret == data_len_err) {
      RCLCPP_ERROR(this->get_logger(), "imuYis320DataProcess error: data_len_err");
    } else if (ret == analysis_ok) {
      sensor_msgs::msg::Imu imu_data;

      // Timestamp
      imu_data.header.stamp = this->get_clock()->now();
      imu_data.header.frame_id = frame_id_;

      // Orientation quaternion (direct from IMU)
      imu_data.orientation.w = g_output_info.attitude.quaternion_data0;
      imu_data.orientation.x = g_output_info.attitude.quaternion_data1;
      imu_data.orientation.y = g_output_info.attitude.quaternion_data2;
      imu_data.orientation.z = g_output_info.attitude.quaternion_data3;

      // Angular velocity: deg/s -> rad/s
      imu_data.angular_velocity.x =
        g_output_info.angle_rate.x / 180.0 * M_PI;
      imu_data.angular_velocity.y =
        g_output_info.angle_rate.y / 180.0 * M_PI;
      imu_data.angular_velocity.z =
        g_output_info.angle_rate.z / 180.0 * M_PI;

      // Linear acceleration [m/s^2]
      imu_data.linear_acceleration.x = g_output_info.accel.x;
      imu_data.linear_acceleration.y = g_output_info.accel.y;
      imu_data.linear_acceleration.z = g_output_info.accel.z;

      // Publish
      imu_publisher_->publish(imu_data);
    } else if (ret == crc_err) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "imuYis320DataProcess: CRC error");
    }
  }

  // ====================================================================
  //  Member variables
  // ====================================================================
  std::string serial_port_;
  std::string topic_name_;
  std::string frame_id_;

  // Communication
  CommunicationBase * m_communication_ptr_{nullptr};
  CommunicationProxy * m_communication_proxy_{nullptr};
  SerailCommunication * serial_communication_ptr_{nullptr};

  // Publisher
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;

  // Receive buffer
  unsigned char imu_data_buffer_[128];
  int imu_data_buffer_index_{0};
};

// ======================================================================
//  main
// ======================================================================
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<Yis320ImuNode>();

  auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  executor->add_node(node);
  executor->spin();

  rclcpp::shutdown();
  return 0;
}
