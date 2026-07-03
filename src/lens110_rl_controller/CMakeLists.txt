cmake_minimum_required(VERSION 3.8)
project(lens110_rl_controller)

# Default to C++17 and C99 for mixed C/C++ sources
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Prevent CMake from treating C sources as C++
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -std=c99")

# Find ROS2 packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Find system libraries (required by actuator controller)
find_package(spdlog REQUIRED)
find_package(fmt REQUIRED)

# --------------------------------------------------------------------
# YIS320 Driver Library
# --------------------------------------------------------------------
set(YIS320_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/yis320/include/robot_sensors)

set(YIS320_SOURCES
  third_party/yis320/src/analysis_data.c
  third_party/yis320/src/communication_proxy.cpp
  third_party/yis320/src/serial_communication.cpp
  third_party/yis320/src/yis320_controller.cpp
)

add_library(yis320_driver STATIC ${YIS320_SOURCES})

target_include_directories(yis320_driver PUBLIC
  ${YIS320_INCLUDE_DIR}
)

ament_target_dependencies(yis320_driver
  rclcpp
  sensor_msgs
  std_msgs
)

# Set C standard for the C source file
set_source_files_properties(
  third_party/yis320/src/analysis_data.c
  PROPERTIES LANGUAGE C
)

# --------------------------------------------------------------------
# yis320_imu_node
# --------------------------------------------------------------------
add_executable(yis320_imu_node
  src/imu/yis320_imu_node.cpp
)

target_include_directories(yis320_imu_node PRIVATE
  ${YIS320_INCLUDE_DIR}
)

target_link_libraries(yis320_imu_node
  yis320_driver
)

ament_target_dependencies(yis320_imu_node
  rclcpp
  sensor_msgs
)

# --------------------------------------------------------------------
# imu_debug_node
# --------------------------------------------------------------------
add_executable(imu_debug_node
  src/imu/imu_subscriber.cpp
  src/nodes/imu_debug_node.cpp
)

target_include_directories(imu_debug_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(imu_debug_node
  rclcpp
  sensor_msgs
  std_msgs
)

# --------------------------------------------------------------------
# test_stand_node  (motor PD stand)
# --------------------------------------------------------------------
set(ACTUATOR_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/actuator_controller)

add_executable(test_stand_node
  src/motor/lens110_motor_interface.cpp
  src/controller/stand_controller.cpp
  src/nodes/test_stand_node.cpp
)

target_include_directories(test_stand_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${ACTUATOR_INCLUDE_DIR}
)

target_link_libraries(test_stand_node
  ${ACTUATOR_INCLUDE_DIR}/libactuator_controller.a
  ${ACTUATOR_INCLUDE_DIR}/libsoem.a
  spdlog::spdlog
  fmt::fmt
  pthread
)

ament_target_dependencies(test_stand_node
  rclcpp
)

# RPATH for setcap compatibility (so the binary finds ROS2 libs without LD_LIBRARY_PATH)
set_target_properties(test_stand_node PROPERTIES
  BUILD_RPATH "/opt/ros/humble/lib"
  INSTALL_RPATH "/opt/ros/humble/lib"
  BUILD_WITH_INSTALL_RPATH FALSE
)

# --------------------------------------------------------------------
# ONNXRuntime
# --------------------------------------------------------------------
set(ONNXRUNTIME_ROOT "" CACHE PATH "ONNXRuntime installation root")

# If user didn't supply a path, search common locations
if(NOT ONNXRUNTIME_ROOT)
  find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime/onnxruntime_cxx_api.h
    PATHS /usr/local/include /usr/include
    NO_DEFAULT_PATH
  )
  find_library(ONNXRUNTIME_LIBRARY onnxruntime
    PATHS /usr/local/lib /usr/lib /usr/lib/x86_64-linux-gnu
    NO_DEFAULT_PATH
  )
else()
  find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime/onnxruntime_cxx_api.h
    PATHS "${ONNXRUNTIME_ROOT}/include" NO_DEFAULT_PATH
  )
  find_library(ONNXRUNTIME_LIBRARY onnxruntime
    PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH
  )
endif()

if(NOT ONNXRUNTIME_INCLUDE_DIR OR NOT ONNXRUNTIME_LIBRARY)
  message(FATAL_ERROR
    "ONNXRuntime not found.\n"
    "  Include: ${ONNXRUNTIME_INCLUDE_DIR}\n"
    "  Library: ${ONNXRUNTIME_LIBRARY}\n"
    "Install ONNXRuntime or set -DONNXRUNTIME_ROOT=/path/to/onnxruntime")
endif()

message(STATUS "ONNXRuntime include: ${ONNXRUNTIME_INCLUDE_DIR}")
message(STATUS "ONNXRuntime library: ${ONNXRUNTIME_LIBRARY}")

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES
  IMPORTED_LOCATION "${ONNXRUNTIME_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${ONNXRUNTIME_INCLUDE_DIR}"
)

# --------------------------------------------------------------------
# onnx_dryrun_node
# --------------------------------------------------------------------
add_executable(onnx_dryrun_node
  src/motor/lens110_motor_interface.cpp
  src/controller/stand_controller.cpp
  src/policy/onnx_policy.cpp
  src/policy/obs_builder.cpp
  src/imu/imu_subscriber.cpp
  src/nodes/onnx_dryrun_node.cpp
)

target_include_directories(onnx_dryrun_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${ACTUATOR_INCLUDE_DIR}
)

target_link_libraries(onnx_dryrun_node
  ${ACTUATOR_INCLUDE_DIR}/libactuator_controller.a
  ${ACTUATOR_INCLUDE_DIR}/libsoem.a
  onnxruntime
  spdlog::spdlog
  fmt::fmt
  pthread
)

ament_target_dependencies(onnx_dryrun_node
  rclcpp
  sensor_msgs
)

# --------------------------------------------------------------------
# keyboard_rl_cmd_node
# --------------------------------------------------------------------
add_executable(keyboard_rl_cmd_node
  src/nodes/keyboard_rl_cmd_node.cpp
)

ament_target_dependencies(keyboard_rl_cmd_node
  rclcpp
  geometry_msgs
)

# --------------------------------------------------------------------
# onnx_keyboard_node  (same deps as onnx_dryrun_node, reads /rl_cmd)
# --------------------------------------------------------------------
add_executable(onnx_keyboard_node
  src/motor/lens110_motor_interface.cpp
  src/controller/stand_controller.cpp
  src/policy/onnx_policy.cpp
  src/policy/obs_builder.cpp
  src/imu/imu_subscriber.cpp
  src/nodes/onnx_keyboard_node.cpp
)

target_include_directories(onnx_keyboard_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${ACTUATOR_INCLUDE_DIR}
)

target_link_libraries(onnx_keyboard_node
  ${ACTUATOR_INCLUDE_DIR}/libactuator_controller.a
  ${ACTUATOR_INCLUDE_DIR}/libsoem.a
  onnxruntime
  spdlog::spdlog
  fmt::fmt
  pthread
)

ament_target_dependencies(onnx_keyboard_node
  rclcpp
  sensor_msgs
  geometry_msgs
)

# --------------------------------------------------------------------
# Install targets
# --------------------------------------------------------------------
install(TARGETS
  yis320_imu_node
  imu_debug_node
  test_stand_node
  onnx_dryrun_node
  onnx_keyboard_node
  keyboard_rl_cmd_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch/
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.py"
)

# Install config files
install(DIRECTORY
  config/
  DESTINATION share/${PROJECT_NAME}/config
  FILES_MATCHING PATTERN "*.yaml" PATTERN "*.json"
)

# Install third_party config files (used by motor stand node)
install(DIRECTORY
  third_party/config/
  DESTINATION share/${PROJECT_NAME}/config
  FILES_MATCHING PATTERN "*.json"
)

ament_package()
