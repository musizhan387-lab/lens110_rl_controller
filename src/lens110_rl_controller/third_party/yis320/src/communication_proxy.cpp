/*
 * @Description: communication proxy implementation
 * @Version: V1.0
 * @Author: zw_1520@163.com
 * @Date: 2025-12-02 15:51:14
 * @LastEditors: zw_1520@163.com
 * @LastEditTime: 2025-12-03 09:20:42
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#include "communication_proxy.h"

using namespace std;

mutex req_queue_mtx;
mutex rsp_queue_mtx;
mutex communication_mtx;

/**
 * @description: get response data from communication instance
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
std::vector<unsigned char> CommunicationProxy::getRspData() {
  std::vector<unsigned char> msg;
  lock_guard<mutex> guard(rsp_queue_mtx);
  if (rsp_queue_.empty()) {
    return msg;
  }
  msg = rsp_queue_.front();
  rsp_queue_.pop();
  return msg;
}

/**
 * @description: receive message thread for listenning
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
void CommunicationProxy::receiveMessageThread() {
  while (true) {
    unsigned char buffer[BUFFER_SIZE] = {0};
    int received_len = this->communicaton_ptr_->readData(buffer, BUFFER_SIZE);
    if (received_len <= 0) {
      continue;
    }
    rsp_queue_mtx.lock();
    if (rsp_queue_.size() < 1000) {
      rsp_queue_.push(vector<unsigned char>(buffer, buffer + received_len));
    } else {
      rsp_queue_.pop();
      rsp_queue_.push(vector<unsigned char>(buffer, buffer + received_len));
    }
    if (rsp_queue_.size() > 1) {
      RCLCPP_INFO(rclcpp::get_logger("communication_proxy"),
                  "receiveMessageThread rsp_queue: %ld.", rsp_queue_.size());
    }
    rsp_queue_mtx.unlock();
    this_thread::sleep_for(chrono::milliseconds(receive_msg_time_unit_));
  }
  this_thread::sleep_for(chrono::milliseconds(receive_msg_time_unit_));
}

/**
 * @description: send message thread entry
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
void CommunicationProxy::sendMessageThead() {
  while (true) {
    if (!req_queue_.empty()) {
      // send data
      lock_guard<mutex> guard(req_queue_mtx);
      vector<unsigned char> msg = req_queue_.front();
      req_queue_.pop();
      unsigned char buffer[BUFFER_SIZE] = {0};
      memcpy(buffer, msg.data(), msg.size() * sizeof(char));
      if (req_queue_.size() > 15) {
        RCLCPP_INFO(rclcpp::get_logger("communication_proxy"),
                    "sendMessageThead msg len: %ld, req_queue: %ld.",
                    msg.size(), req_queue_.size());
      }
      // for (unsigned int i = 0; i < msg.size(); i++) {
      //   RCLCPP_INFO(rclcpp::get_logger("communication_proxy"), "%02x ",
      //               buffer[i]);
      // }
      printf("\n");
      RCLCPP_INFO(rclcpp::get_logger("communication_proxy"),
                  "sendMessageThead send data start.");
      this->communicaton_ptr_->writeData(buffer, msg.size());
    }
    this_thread::sleep_for(chrono::milliseconds(send_msg_time_unit_));
  }
}

/**
 * @description: send message
 * @param {unsigned char*} msg
 * @param {int} len
 * @return {*}
 * @author: wei.zheng@corenetic.ai
 */
void CommunicationProxy::sendMessage(unsigned char *msg, int len) {
  lock_guard<mutex> guard(req_queue_mtx);
  req_queue_.push(vector<unsigned char>(msg, msg + len));
}