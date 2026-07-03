/*
 * @Description: Keyboard RL command node — publishes /rl_cmd (Twist)
 *               based on terminal input (raw mode, no echo, no Enter).
 * @Version: V1.1
 * @Date: 2025-12-09
 * Copyright (C) 2024-2050 Lens All rights reserved.
 */

#include <atomic>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <termios.h>
#include <unistd.h>

using namespace std::chrono_literals;

// ======================================================================
//  RAII terminal guard — saves settings on construction, restores on exit
// ======================================================================
class TerminalGuard {
public:
  TerminalGuard() {
    if (tcgetattr(STDIN_FILENO, &original_) == 0) {
      saved_ = true;
      struct termios raw = original_;
      cfmakeraw(&raw);
      raw.c_lflag |= ISIG;   // keep Ctrl+C → SIGINT
      tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    }
  }
  ~TerminalGuard() {
    if (saved_) tcsetattr(STDIN_FILENO, TCSANOW, &original_);
  }
  TerminalGuard(const TerminalGuard &) = delete;
  TerminalGuard & operator=(const TerminalGuard &) = delete;

private:
  struct termios original_{};
  bool saved_{false};
};

// ======================================================================
//  Shared command state (protected by mutex)
// ======================================================================
struct RlCmdState {
  double vx   = 0.0;
  double vy   = 0.0;
  double dyaw = 0.0;
  std::mutex mtx;
};

// ======================================================================
//  Keyboard reader thread
// ======================================================================
static void keyboardThread(RlCmdState & state, std::atomic<bool> & running) {
  constexpr double kVxMax   =  0.3;
  constexpr double kVxMin   = -0.2;
  constexpr double kVyMax   =  0.1;
  constexpr double kVyMin   = -0.1;
  constexpr double kDyawMax =  0.4;
  constexpr double kDyawMin = -0.4;

  constexpr double kVxStep   = 0.05;
  constexpr double kVyStep   = 0.03;
  constexpr double kDyawStep = 0.10;

  while (running) {
    char c = '\0';
    ssize_t n = read(STDIN_FILENO, &c, 1);

    if (n <= 0) {
      // EINTR or EOF — brief sleep and retry
      std::this_thread::sleep_for(10ms);
      continue;
    }

    std::lock_guard<std::mutex> lock(state.mtx);

    switch (c) {
      case 'w':
        state.vx += kVxStep;
        if (state.vx > kVxMax) state.vx = kVxMax;
        break;
      case 's':
        state.vx -= kVxStep;
        if (state.vx < kVxMin) state.vx = kVxMin;
        break;
      case 'a':
        state.vy += kVyStep;
        if (state.vy > kVyMax) state.vy = kVyMax;
        break;
      case 'd':
        state.vy -= kVyStep;
        if (state.vy < kVyMin) state.vy = kVyMin;
        break;
      case 'q':
        state.dyaw += kDyawStep;
        if (state.dyaw > kDyawMax) state.dyaw = kDyawMax;
        break;
      case 'e':
        state.dyaw -= kDyawStep;
        if (state.dyaw < kDyawMin) state.dyaw = kDyawMin;
        break;
      case 'x':
      case ' ':
        state.vx   = 0.0;
        state.vy   = 0.0;
        state.dyaw = 0.0;
        break;
      case '\x03':   // Ctrl+C byte — trigger graceful shutdown
        running = false;
        rclcpp::shutdown();
        break;
      default:
        break;
    }
  }
}

// ======================================================================
//  Node class
// ======================================================================
class KeyboardRlCmdNode : public rclcpp::Node {
public:
  explicit KeyboardRlCmdNode(RlCmdState & state)
      : Node("keyboard_rl_cmd_node"), state_(state)
  {
    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/rl_cmd", 10);

    // 20 Hz publishing timer
    timer_ = this->create_wall_timer(
        50ms, [this]() { timerCallback(); });
  }

private:
  void timerCallback() {
    geometry_msgs::msg::Twist msg;

    {
      std::lock_guard<std::mutex> lock(state_.mtx);
      msg.linear.x  = state_.vx;
      msg.linear.y  = state_.vy;
      msg.angular.z = state_.dyaw;
    }

    publisher_->publish(msg);

    // Overwrite the same status line every 0.5 s
    static int tick = 0;
    if (++tick % 10 == 0) {
      printf("\r[vx=%+.2f vy=%+.2f dyaw=%+.2f]",
             msg.linear.x, msg.linear.y, msg.angular.z);
      fflush(stdout);
    }
  }

  RlCmdState & state_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// ======================================================================
//  main
// ======================================================================
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);

  TerminalGuard term_guard;   // saves terminal, restores on scope exit

  std::cout << "\n"
    "Keyboard RL command node started.\n"
    "  w/s: vx   a/d: vy   q/e: dyaw\n"
    "  x / SPACE: stop   Ctrl+C: quit\n"
    "  publishing /rl_cmd at 20 Hz ...\n\n";

  RlCmdState state;
  std::atomic<bool> running{true};

  std::thread kb_thread(keyboardThread, std::ref(state), std::ref(running));

  auto node = std::make_shared<KeyboardRlCmdNode>(state);

  rclcpp::spin(node);   // blocks until SIGINT or rclcpp::shutdown()

  // --- Clean-up ---
  running = false;
  if (kb_thread.joinable()) kb_thread.join();

  printf("\n\nKeyboard node stopped.\n");
  rclcpp::shutdown();
  return 0;
}
