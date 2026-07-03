/*
 * @Description: serial communication proxy interface
 * @Version: V1.0
 * @Author: zw_1520@163.com
 * @Date: 2025-12-02 15:51:14
 * @LastEditors: zw_1520@163.com
 * @LastEditTime: 2025-12-03 11:23:05
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#ifndef __SERIAL_COMMUNICATION_H__
#define __SERIAL_COMMUNICATION_H__

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <termios.h>
#include <unistd.h>

#include <cmath>
#include <ctime>
#include <iostream>

#include "communication_base.h"

typedef enum { COM0 = 0, COM1, COM2, COM3, ttyUSB0, ttyUSB1, ttyUSB2 } ComPort;
typedef enum {
  BAUD_RATE_2400 = 0,
  BAUD_RATE_4800 = 1,
  BAUD_RATE_9600 = 2,
  BAUD_RATE_19200 = 3,
  BAUD_RATE_38400 = 4,
  BAUD_RATE_57600 = 5,
  BAUD_RATE_115200 = 6,
  BAUD_RATE_230400 = 7,
  BAUD_RATE_460800 = 8,
  BAUD_RATE_921600 = 9
} BaudRate;
using namespace std;

class SerailCommunication : public CommunicationBase {
public:
  SerailCommunication() { serial_fd_ = 0; }
  int readData(unsigned char *data, int data_length);
  int writeData(const unsigned char *data, int data_length);
  bool init(string serial_name, int speed, int data_bits, int stop_bits,
            int parity);

private:
  int baudRate(int baud_rate);
  int setPara(int serial_fd, int speed, int data_bits, int stop_bits,
              int parity);
  int openPort(string serial_device_name);
  void closePort(int fd);

private:
  int serial_fd_;
  string uart_name_;
  time_t last_move_time_;
};

#endif