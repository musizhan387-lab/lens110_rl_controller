/*
 * @Description: communication proxy interface
 * @Version: V1.0
 * @Author: zw_1520@163.com
 * @Date: 2025-12-02 15:51:14
 * @LastEditors: zw_1520@163.com
 * @LastEditTime: 2025-12-03 09:17:18
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#ifndef __COMMUNICATION_PROXY_H__
#define __COMMUNICATION_PROXY_H__
#include <arpa/inet.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <vector>

#include "communication_base.h"

using namespace std;
using std::placeholders::_1;

class CommunicationProxy {
private:
  CommunicationBase *communicaton_ptr_;

public:
  CommunicationProxy(CommunicationBase *communicaton_ptr,
                     int send_msg_time_unit = 5,
                     int receive_msg_time_unit = 1) {
    send_msg_time_unit_ = send_msg_time_unit;
    receive_msg_time_unit_ = receive_msg_time_unit;
    RCLCPP_INFO(rclcpp::get_logger("communication_proxy"),
                "send_msg_time_unit_: %dms, receive_msg_time_unit_: %dms.",
                send_msg_time_unit_, receive_msg_time_unit_);
    this->communicaton_ptr_ = communicaton_ptr;
    thread receive_thread(&CommunicationProxy::receiveMessageThread, this);
    receive_thread.detach();
    thread send_thread(&CommunicationProxy::sendMessageThead, this);
    send_thread.detach();
  }

public:
  queue<vector<unsigned char>> req_queue_;
  queue<int> rsp_len_to_req;
  queue<vector<unsigned char>> rsp_queue_;
  bool init() { return true; }
  std::vector<unsigned char> getRspData();
  void receiveMessageThread();
  void sendMessageThead();
  void sendMessage(unsigned char *msg, int len);
  int send_msg_time_unit_;    // millisecond
  int receive_msg_time_unit_; // millisecond
};

#endif