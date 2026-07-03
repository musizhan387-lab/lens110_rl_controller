/*
 * @Description: serial communication implementation
 * @Version: V1.0
 * @Author: zw_1520@163.com
 * @Date: 2025-12-02 15:51:14
 * @LastEditors: zw_1520@163.com
 * @LastEditTime: 2025-12-04 10:03:06
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#include "serial_communication.h"

#include <mutex>
#include <rclcpp/rclcpp.hpp>

std::mutex serial_communication_mtx;

/**
 * @description: init serial communication parameters
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
bool SerailCommunication::init(std::string serial_name, int speed,
                               int data_bits, int stop_bits, int parity) {
  serial_fd_ = openPort(serial_name.c_str());
  if (serial_fd_ < 0) {
    RCLCPP_INFO(rclcpp::get_logger("serial_communication"),
                "Init serial device: %s failed. ", serial_name.c_str());
    return false;
  } else {
    int result = setPara(serial_fd_, speed, data_bits, stop_bits, parity);
    if (result != 0) {
      RCLCPP_INFO(rclcpp::get_logger("serial_communication"),
                  "Set serial parameters failed.");
      return false;
    }
    RCLCPP_INFO(rclcpp::get_logger("serial_communication"),
                "Init serail %s success.", serial_name.c_str());
  }
  return true;
}

/**
 * @description: set serial communication baud rate
 * @param {int} baud_rate: serial communication baud rate.
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
int SerailCommunication::baudRate(int baud_rate) {
  switch (baud_rate) {
  case BAUD_RATE_2400:
    return (B2400);
  case BAUD_RATE_4800:
    return (B4800);
  case BAUD_RATE_9600:
    return (B9600);
  case BAUD_RATE_19200:
    return (B19200);
  case BAUD_RATE_38400:
    return (B38400);
  case BAUD_RATE_57600:
    return (B57600);
  case BAUD_RATE_115200:
    return (B115200);
  case BAUD_RATE_230400:
    return (B230400);
  case BAUD_RATE_460800:
    return (B460800);
  case BAUD_RATE_921600:
    return (B921600);
  default:
    return (B9600);
  }
}

/**
 * @description: set serical communication parameters
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
int SerailCommunication::setPara(int serial_fd, int speed, int data_bits,
                                 int stop_bits, int parity) {
  struct termios serial_termios;
  bzero(&serial_termios, sizeof(serial_termios));
  cfmakeraw(&serial_termios);

  serial_termios.c_cflag = baudRate(speed);
  serial_termios.c_cflag |= CLOCAL | CREAD;
  serial_termios.c_cflag &= ~CSIZE;

  // // 启用硬件流控制 (RTS/CTS)
  // serial_termios.c_cflag |= CRTSCTS;

  // // 禁用软件流控制
  // serial_termios.c_iflag &= ~(IXON | IXOFF | IXANY);

  // Sets data bits
  switch (data_bits) {
  case 0:
    serial_termios.c_cflag |= CS5;
    break;
  case 1:
    serial_termios.c_cflag |= CS6;
    break;
  case 2:
    serial_termios.c_cflag |= CS7;
    break;
  case 3:
    serial_termios.c_cflag |= CS8;
    break;
  default:
    serial_termios.c_cflag |= CS8;
    break;
  }

  // Sets parity
  switch (parity) {
  case 0:
    serial_termios.c_cflag &= ~PARENB; // Clear parity enable
    break;
  case 1:
    serial_termios.c_cflag |= PARENB; // Enables parity
    serial_termios.c_cflag &= ~PARODD;
    break;
  case 2:
    serial_termios.c_cflag |= PARENB;
    serial_termios.c_cflag |= ~PARODD;
    break;

  default:
    serial_termios.c_cflag &= ~PARENB; // Clear parity enable
    break;
  }

  // Sets stop Bit
  switch (stop_bits) {
  case 1:
    serial_termios.c_cflag &= ~CSTOPB;
    break;
  case 2:
    serial_termios.c_cflag |= CSTOPB;
    break;
  default:
    serial_termios.c_cflag &= ~CSTOPB;
    break;
  }

  tcflush(serial_fd, TCIFLUSH);
  tcflush(serial_fd, TCOFLUSH);

  serial_termios.c_cc[VTIME] = 1;
  serial_termios.c_cc[VMIN] = 1;

  tcflush(serial_fd, TCIFLUSH);
  return tcsetattr(serial_fd, TCSANOW, &serial_termios);
}

/**
 * @description: send data by serial
 * @param {unsigned char} *data
 * @param {int} datalength
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
int SerailCommunication::writeData(const unsigned char *data, int data_length) {
  lock_guard<mutex> guard(serial_communication_mtx);

  if (serial_fd_ < 0) {
    return -1;
  }

  int len = 0, total_len = 0; // modify8.
  for (total_len = 0; total_len < data_length;) {
    len = 0;
    len = write(serial_fd_, &data[total_len], data_length - total_len);
    RCLCPP_INFO(rclcpp::get_logger("serial_communication"),
                "WriteData: write len: %d.", len);
    if (len > 0) {
      total_len += len;
    } else if (len <= 0) {
      len = -1;

      break;
    }
  }
  return len;
}

/**
 * @description: receive data from serial
 * @param {unsigned char} *data
 * @param {int} data_length
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
int SerailCommunication::readData(unsigned char *data, int data_length) {
  if (serial_fd_ < 0) {
    return -1;
  }

  int len = 0;
  memset(data, 0, data_length);
  int max_fd = 0;
  fd_set read_set = {0};

  struct timeval tv;
  FD_ZERO(&read_set);
  FD_SET((unsigned int)serial_fd_, &read_set);

  max_fd = serial_fd_ + 1;

  // Sets select timeout duration
  tv.tv_sec = 0;
  tv.tv_usec = 10000;
  int select_rt = select(max_fd, &read_set, NULL, NULL, &tv);
  if (select_rt < 0) {
    RCLCPP_INFO(rclcpp::get_logger("serial_communication"),
                "ReadData: select error: %d.", select_rt);
    return -1;
  }

  int return_value = FD_ISSET(serial_fd_, &read_set);
  if (return_value) {
    lock_guard<mutex> guard(serial_communication_mtx);
    len = read(serial_fd_, data, data_length);
  }
  return len;
}

/**
 * @description: close serial port
 * @param {int} fd
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
void SerailCommunication::closePort(int fd) {
  struct termios termios_old;
  memset(&termios_old, 0, sizeof(termios_old));
  if (fd > 0) {
    tcsetattr(fd, TCSADRAIN, &termios_old);

    ::close(fd);
  }
}

/**
 * @description: open serial port
 * @param {string} serial_device_name
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
int SerailCommunication::openPort(string serial_device_name) {
  int fd = open(serial_device_name.c_str(),
                O_RDWR | O_NOCTTY |
                    O_NONBLOCK); // O_RDWR | O_NOCTTY | O_NDELAY //O_NONBLOCK

  if (fd < 0) {
    return -1;
  }
  struct termios termios_old;
  tcgetattr(fd, &termios_old);
  return fd;
}