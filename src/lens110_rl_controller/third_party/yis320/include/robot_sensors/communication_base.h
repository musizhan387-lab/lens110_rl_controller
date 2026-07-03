/*
 * @Description: communication base interface
 * @Version: V1.0
 * @Author: zw_1520@163.com
 * @Date: 2025-12-02 15:51:14
 * @LastEditors: zw_1520@163.com
 * @LastEditTime: 2025-12-03 09:16:57
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#ifndef __COMMUNICATION_BASE__
#define __COMMUNICATION_BASE__

#define BUFFER_SIZE 1024

class CommunicationBase {
public:
  virtual int writeData(const unsigned char *data, int data_length) = 0;
  virtual int readData(unsigned char *data, int data_length) = 0;
};

#endif