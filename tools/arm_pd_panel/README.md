# LENS110 Standalone Arm Panel

This is a small standalone web panel for the 8 LENS110 arm joints only.

It publishes:

- `/arm_cmd` (`sensor_msgs/msg/JointState`) at 20 Hz when enabled

It subscribes:

- `/joint_states` (`sensor_msgs/msg/JointState`) for actual arm feedback

Default access target:

- Wired robot address: `http://192.168.8.10:8081/`
- Wireless address `192.168.3.157` is intentionally not the recommended path.

## Start

Terminal on the robot:

```bash
cd /home/lens/lens110_rl_controller
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=111
export ROS_LOCALHOST_ONLY=0
python3 tools/arm_pd_panel/app.py --host 0.0.0.0 --port 8081
```

Then open:

```text
http://192.168.8.10:8081/
```

## Important

The panel does not start or stop ONNX, IMU, keyboard control, motors, or the old
web panel. Start your normal robot terminals separately.

The Kp/Kd fields are currently tuning notes only. They are saved to:

```text
/home/lens/lens110_rl_controller/tools/arm_pd_panel/arm_pd_notes.json
```

The current `onnx_keyboard_node` accepts `/arm_cmd` targets, but it does not yet
accept runtime arm-PD commands. To make Kp/Kd values take effect live, add a
small subscriber or parameter path in `onnx_keyboard_node` and feed those values
into the arm entries of `walk_kp` / `walk_kd`.
