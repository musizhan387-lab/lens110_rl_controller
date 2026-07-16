#!/usr/bin/env python3
"""
Standalone LENS110 arm panel.

This tool only controls the 8 arm joints through /arm_cmd and monitors
/joint_states. It does not start or stop the walking controller.
"""

import argparse
import json
import math
import os
import subprocess
import threading
import time
from pathlib import Path

from flask import Flask, jsonify, render_template, request

ROS_DOMAIN_ID = os.environ.get("ROS_DOMAIN_ID", "111")
ROS_LOCALHOST_ONLY = os.environ.get("ROS_LOCALHOST_ONLY", "0")
os.environ["ROS_DOMAIN_ID"] = ROS_DOMAIN_ID
os.environ["ROS_LOCALHOST_ONLY"] = ROS_LOCALHOST_ONLY

ARM_JOINTS = [
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
]

# Raw motor/controller coordinates used by onnx_keyboard_node /arm_cmd.
ARM_DEFAULT_RAW = {
    "left_shoulder_pitch_joint": 0.4,
    "left_shoulder_roll_joint": 0.2,
    "left_shoulder_yaw_joint": 0.0,
    "left_elbow_joint": 0.8,
    "right_shoulder_pitch_joint": -0.4,
    "right_shoulder_roll_joint": -0.2,
    "right_shoulder_yaw_joint": 0.0,
    "right_elbow_joint": 0.8,
}

# Per-joint mechanical limits (rad), with a 0.1 rad safety buffer on each side.
# Only the 8 arm joints are listed, in controller raw coordinates.
ARM_JOINT_LIMITS = {
    "left_shoulder_pitch_joint":  (-3.567811, 1.490753),
    "left_shoulder_roll_joint":   (0.020500, 3.118891),
    "left_shoulder_yaw_joint":    (-1.822484, 1.827367),
    "left_elbow_joint":           (-0.000862, 2.127054),
    "right_shoulder_pitch_joint": (-1.477935, 3.570558),
    "right_shoulder_roll_joint":  (-3.117975, -0.023857),
    "right_shoulder_yaw_joint":   (-1.821874, 1.832555),
    "right_elbow_joint":          (0.003410, 2.131022),
}

# Same arm sign mapping as onnx_keyboard_node.cpp convertToUrdfJointPosition().
RAW_TO_VISUAL_SIGN = {
    "left_shoulder_pitch_joint": 1.0,
    "left_shoulder_roll_joint": 1.0,
    "left_shoulder_yaw_joint": 1.0,
    "left_elbow_joint": -1.0,
    "right_shoulder_pitch_joint": -1.0,
    "right_shoulder_roll_joint": 1.0,
    "right_shoulder_yaw_joint": 1.0,
    "right_elbow_joint": -1.0,
}

# These match the current controller constants found in StandController.
PD_PRESETS = {
    "walk": {"kp": 20.0, "kd": 1.0},
    "stand": {"kp": 100.0, "kd": 2.0},
}

LIMIT_MARGIN_RAD = math.pi / 2.0
PUBLISH_HZ = 20.0
JOINT_STATE_STALE_SEC = 1.0
CONFIG_PATH = Path(__file__).with_name("arm_pd_notes.json")

app = Flask(__name__)


def raw_to_visual(joint, raw):
    return RAW_TO_VISUAL_SIGN[joint] * raw


def visual_to_raw(joint, visual):
    return RAW_TO_VISUAL_SIGN[joint] * visual


class ArmBridge:
    def __init__(self):
        self.lock = threading.Lock()
        self.enabled = False
        self.targets_raw = dict(ARM_DEFAULT_RAW)
        self.actual_visual = {name: None for name in ARM_JOINTS}
        self.last_joint_state_time = 0.0
        self.last_joint_state_source = ""
        self.last_publish_time = 0.0
        self.running = True
        self.ros_ok = False
        self.error = ""
        self.pd_notes = self._load_pd_notes()

        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from sensor_msgs.msg import JointState
        except Exception as exc:
            self.error = f"ROS import failed: {exc}"
            return

        self.rclpy = rclpy
        self.JointState = JointState
        self.executor_cls = SingleThreadedExecutor
        self.node = None
        self.publisher = None
        self.executor = None
        self.spin_thread = None
        self.publish_thread = None
        self.joint_state_sub = None
        self.echo_thread = None
        self.echo_proc = None
        self.echo_error = ""

        try:
            if not rclpy.ok():
                rclpy.init(args=None)
            self.node = rclpy.create_node("arm_pd_panel")
            self.publisher = self.node.create_publisher(JointState, "/arm_cmd", 10)
            self.joint_state_sub = self.node.create_subscription(
                JointState, "/joint_states", self._joint_state_cb, 10
            )
            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.node)
            self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
            self.spin_thread.start()
            self.publish_thread = threading.Thread(target=self._publish_loop, daemon=True)
            self.publish_thread.start()
            self.echo_thread = threading.Thread(target=self._joint_state_echo_loop, daemon=True)
            self.echo_thread.start()
            self.ros_ok = True
        except Exception as exc:
            self.error = f"ROS bridge failed: {exc}"

    def _load_pd_notes(self):
        defaults = {}
        for name in ARM_JOINTS:
            kp = PD_PRESETS["walk"]["kp"]
            if "shoulder_pitch" in name:
                kp += 3.0
            defaults[name] = {
                "kp": kp,
                "kd": PD_PRESETS["walk"]["kd"],
            }
        if not CONFIG_PATH.exists():
            return defaults
        try:
            data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        except Exception:
            return defaults
        for name in ARM_JOINTS:
            if name in data:
                defaults[name]["kp"] = float(data[name].get("kp", defaults[name]["kp"]))
                defaults[name]["kd"] = float(data[name].get("kd", defaults[name]["kd"]))
        return defaults

    def _save_pd_notes(self):
        CONFIG_PATH.write_text(
            json.dumps(self.pd_notes, indent=2, sort_keys=True),
            encoding="utf-8",
        )

    def _joint_state_cb(self, msg):
        updates = {}
        for name, pos in zip(msg.name, msg.position):
            if name in self.actual_visual and math.isfinite(pos):
                updates[name] = float(pos)
        if not updates:
            return
        with self.lock:
            self.actual_visual.update(updates)
            self.last_joint_state_time = time.time()
            self.last_joint_state_source = "rclpy"

    def _parse_joint_state_echo_block(self, lines):
        names = []
        positions = []
        mode = None
        for line in lines:
            stripped = line.strip()
            if stripped == "name:":
                mode = "name"
                continue
            if stripped == "position:":
                mode = "position"
                continue
            if stripped in ("velocity: []", "effort: []") or stripped.startswith(("velocity:", "effort:", "header:")):
                mode = None
                continue
            if not stripped.startswith("- "):
                continue
            value = stripped[2:].strip()
            if mode == "name":
                names.append(value)
            elif mode == "position":
                try:
                    positions.append(float(value))
                except ValueError:
                    pass
        if len(names) != len(positions):
            return
        updates = {}
        for name, pos in zip(names, positions):
            if name in self.actual_visual and math.isfinite(pos):
                updates[name] = pos
        if not updates:
            return
        with self.lock:
            self.actual_visual.update(updates)
            self.last_joint_state_time = time.time()
            self.last_joint_state_source = "ros2_echo"

    def _joint_state_echo_loop(self):
        while self.running:
            try:
                result = subprocess.run(
                    ["timeout", "8", "ros2", "topic", "echo", "/joint_states", "--once"],
                    capture_output=True,
                    text=True,
                    timeout=10.0,
                )
                if result.returncode == 0 and result.stdout.strip():
                    self._parse_joint_state_echo_block(result.stdout.splitlines())
                    with self.lock:
                        self.echo_error = ""
                elif result.returncode != 124:
                    with self.lock:
                        self.echo_error = (
                            f"ros2 topic echo --once rc={result.returncode}: "
                            f"{result.stderr.strip() or result.stdout.strip()}"
                        )[:240]
                else:
                    with self.lock:
                        self.echo_error = "timeout 8 ros2 topic echo /joint_states --once timed out"
            except subprocess.TimeoutExpired:
                with self.lock:
                    self.echo_error = "subprocess timeout after 10s: ros2 topic echo /joint_states --once"
            except Exception as exc:
                with self.lock:
                    self.echo_error = str(exc)
            if self.running:
                time.sleep(0.5)

    def _publish_loop(self):
        period = 1.0 / PUBLISH_HZ
        while self.running:
            time.sleep(period)
            if not self.ros_ok:
                continue
            with self.lock:
                if not self.enabled:
                    continue
                targets = dict(self.targets_raw)
            msg = self.JointState()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.name = ARM_JOINTS[:]
            msg.position = [targets[name] for name in ARM_JOINTS]
            self.publisher.publish(msg)
            with self.lock:
                self.last_publish_time = time.time()

    def _clamp_raw(self, joint, value):
        lo, hi = ARM_JOINT_LIMITS.get(joint, (None, None))
        if lo is not None and hi is not None:
            return max(lo, min(hi, float(value)))
        # fallback for joints without explicit limits
        default = ARM_DEFAULT_RAW[joint]
        return max(default - LIMIT_MARGIN_RAD, min(default + LIMIT_MARGIN_RAD, float(value)))

    def set_targets(self, targets):
        bad = []
        with self.lock:
            for name, value in targets.items():
                if name not in self.targets_raw:
                    bad.append(name)
                    continue
                try:
                    value = float(value)
                except (TypeError, ValueError):
                    bad.append(name)
                    continue
                if not math.isfinite(value):
                    bad.append(name)
                    continue
                self.targets_raw[name] = self._clamp_raw(name, value)
        if bad:
            return False, "invalid target joints: " + ", ".join(bad)
        return True, "targets updated"

    def set_enabled(self, enabled):
        with self.lock:
            self.enabled = bool(enabled)
        return True, "publisher enabled" if enabled else "publisher disabled"

    def hold_actual(self):
        with self.lock:
            missing = [name for name in ARM_JOINTS if self.actual_visual.get(name) is None]
            if missing:
                return False, "missing actual state: " + ", ".join(missing)
            for name in ARM_JOINTS:
                self.targets_raw[name] = self._clamp_raw(
                    name, visual_to_raw(name, self.actual_visual[name])
                )
        return True, "targets copied from actual pose"

    def reset_targets(self):
        with self.lock:
            self.targets_raw = dict(ARM_DEFAULT_RAW)
        return True, "targets reset to defaults"

    def set_pd_notes(self, notes):
        bad = []
        with self.lock:
            for name, values in notes.items():
                if name not in self.pd_notes:
                    bad.append(name)
                    continue
                try:
                    kp = float(values.get("kp", self.pd_notes[name]["kp"]))
                    kd = float(values.get("kd", self.pd_notes[name]["kd"]))
                except (TypeError, ValueError):
                    bad.append(name)
                    continue
                if not math.isfinite(kp) or not math.isfinite(kd) or kp < 0.0 or kd < 0.0:
                    bad.append(name)
                    continue
                self.pd_notes[name] = {"kp": kp, "kd": kd}
            self._save_pd_notes()
        if bad:
            return False, "invalid PD rows: " + ", ".join(bad)
        return True, "PD notes saved"

    def status(self):
        now = time.time()
        with self.lock:
            targets = dict(self.targets_raw)
            actual = dict(self.actual_visual)
            pd_notes = json.loads(json.dumps(self.pd_notes))
            enabled = self.enabled
            last_js = self.last_joint_state_time
            last_js_source = self.last_joint_state_source
            echo_error = self.echo_error
            last_pub = self.last_publish_time
        js_age = None if last_js <= 0 else now - last_js
        pub_age = None if last_pub <= 0 else now - last_pub
        rows = []
        for name in ARM_JOINTS:
            raw = targets[name]
            visual_target = raw_to_visual(name, raw)
            actual_visual = actual.get(name)
            err = None if actual_visual is None else visual_target - actual_visual
            lo, hi = ARM_JOINT_LIMITS.get(name, (None, None))
            if lo is None or hi is None:
                default = ARM_DEFAULT_RAW[name]
                lo = default - LIMIT_MARGIN_RAD
                hi = default + LIMIT_MARGIN_RAD
            rows.append({
                "name": name,
                "target_raw": raw,
                "target_visual": visual_target,
                "actual_visual": actual_visual,
                "error_visual": err,
                "min": lo,
                "max": hi,
                "kp_note": pd_notes[name]["kp"],
                "kd_note": pd_notes[name]["kd"],
            })
        return {
            "ros_ok": self.ros_ok,
            "error": self.error,
            "enabled": enabled,
            "domain_id": ROS_DOMAIN_ID,
            "localhost_only": ROS_LOCALHOST_ONLY,
            "publish_hz": PUBLISH_HZ,
            "last_joint_state_age": js_age,
            "last_joint_state_source": last_js_source,
            "joint_state_stale": js_age is None or js_age > JOINT_STATE_STALE_SEC,
            "echo_error": echo_error,
            "last_publish_age": pub_age,
            "matched_joint_count": sum(1 for value in actual.values() if value is not None),
            "pd_runtime_supported": False,
            "pd_note_path": str(CONFIG_PATH),
            "joints": rows,
        }

    def shutdown(self):
        self.running = False
        with self.lock:
            self.enabled = False
        try:
            if self.echo_proc is not None and self.echo_proc.poll() is None:
                self.echo_proc.terminate()
        except Exception:
            pass
        try:
            if self.executor is not None:
                self.executor.shutdown()
        except Exception:
            pass
        for thread in (self.spin_thread, self.publish_thread, self.echo_thread):
            try:
                if thread is not None and thread.is_alive():
                    thread.join(timeout=1.0)
            except Exception:
                pass
        try:
            if self.node is not None:
                self.node.destroy_node()
        except Exception:
            pass
        try:
            if hasattr(self, "rclpy") and self.rclpy.ok():
                self.rclpy.shutdown()
        except Exception:
            pass


bridge = ArmBridge()


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/api/status")
def api_status():
    return jsonify(bridge.status())


@app.route("/api/targets", methods=["POST"])
def api_targets():
    data = request.get_json(force=True) or {}
    ok, msg = bridge.set_targets(data.get("targets", {}))
    if "enabled" in data:
        ok2, msg2 = bridge.set_enabled(data.get("enabled"))
        ok = ok and ok2
        msg = msg + "; " + msg2
    return jsonify({"ok": ok, "msg": msg, "status": bridge.status()})


@app.route("/api/enable", methods=["POST"])
def api_enable():
    data = request.get_json(force=True) or {}
    ok, msg = bridge.set_enabled(bool(data.get("enabled", False)))
    return jsonify({"ok": ok, "msg": msg, "status": bridge.status()})


@app.route("/api/hold_actual", methods=["POST"])
def api_hold_actual():
    ok, msg = bridge.hold_actual()
    return jsonify({"ok": ok, "msg": msg, "status": bridge.status()})


@app.route("/api/reset_targets", methods=["POST"])
def api_reset_targets():
    ok, msg = bridge.reset_targets()
    return jsonify({"ok": ok, "msg": msg, "status": bridge.status()})


@app.route("/api/pd_notes", methods=["POST"])
def api_pd_notes():
    data = request.get_json(force=True) or {}
    ok, msg = bridge.set_pd_notes(data.get("pd", {}))
    return jsonify({"ok": ok, "msg": msg, "status": bridge.status()})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8081)
    args = parser.parse_args()
    print("LENS110 standalone arm panel")
    print(f"ROS_DOMAIN_ID={ROS_DOMAIN_ID} ROS_LOCALHOST_ONLY={ROS_LOCALHOST_ONLY}")
    print(f"http://{args.host}:{args.port}")
    app.run(host=args.host, port=args.port, debug=False)


if __name__ == "__main__":
    try:
        main()
    finally:
        bridge.shutdown()
