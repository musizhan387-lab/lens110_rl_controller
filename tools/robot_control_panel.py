#!/usr/bin/env python3
"""
LENS110 Robot Control Panel — Tkinter GUI for one-click node launch/stop.

Usage:
    cd ~/lens110_rl_controller
    sudo -E python3 tools/robot_control_panel.py
"""

import subprocess
import signal
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk, scrolledtext

# ---- paths ----
ROS2_SETUP   = "/opt/ros/humble/setup.bash"
WS_SETUP     = "/home/lens/lens110_rl_controller/install/setup.bash"
ENV_EXPORTS  = "export ROS_DOMAIN_ID=0 && export ROS_LOCALHOST_ONLY=0"

# ---- node commands (bash -c, no inner sudo) ----
CMD_IMU = (
    f"source {ROS2_SETUP} && source {WS_SETUP} && {ENV_EXPORTS} && "
    "ros2 launch lens110_rl_controller imu_yis320.launch.py"
)
CMD_KEYBOARD = (
    f"source {ROS2_SETUP} && source {WS_SETUP} && {ENV_EXPORTS} && "
    "ros2 run lens110_rl_controller keyboard_rl_cmd_node"
)
CMD_ONNX_KEYBOARD = (
    f"source {ROS2_SETUP} && source {WS_SETUP} && {ENV_EXPORTS} && "
    "ros2 run lens110_rl_controller onnx_keyboard_node"
)
CMD_ONNX_DRYRUN = (
    f"source {ROS2_SETUP} && source {WS_SETUP} && {ENV_EXPORTS} && "
    "ros2 run lens110_rl_controller onnx_dryrun_node"
)
CMD_IMU_HZ = (
    f"source {ROS2_SETUP} && source {WS_SETUP} && {ENV_EXPORTS} && "
    "timeout 5 ros2 topic hz /imu"
)
CMD_RL_CMD_ECHO = (
    f"source {ROS2_SETUP} && source {WS_SETUP} && {ENV_EXPORTS} && "
    "timeout 5 ros2 topic echo /rl_cmd"
)


class RobotControlPanel:
    def __init__(self, root):
        self.root = root
        root.title("LENS110 Robot Control Panel")
        root.geometry("700x600")
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        # process handles
        self.procs = {
            "imu": None,
            "keyboard": None,
            "onnx": None,       # only one ONNX at a time
            "check": None,      # transient: topic hz / echo
        }
        self.onnx_active = None  # "keyboard" or "dryrun" or None

        self.build_ui()

    # ==================================================================
    #  UI layout
    # ==================================================================
    def build_ui(self):
        # -- top frame: buttons --
        btn_frame = ttk.Frame(self.root, padding=10)
        btn_frame.pack(fill=tk.X)

        ttk.Label(btn_frame, text="Node Control", font=("", 12, "bold")).grid(
            row=0, column=0, columnspan=2, pady=(0, 8), sticky="w")

        # row 1
        ttk.Button(btn_frame, text="Start IMU", command=self.start_imu,
                   width=22).grid(row=1, column=0, padx=2, pady=2)
        ttk.Button(btn_frame, text="Stop IMU", command=self.stop_imu,
                   width=22).grid(row=1, column=1, padx=2, pady=2)

        # row 2
        ttk.Button(btn_frame, text="Start Keyboard", command=self.start_keyboard,
                   width=22).grid(row=2, column=0, padx=2, pady=2)
        ttk.Button(btn_frame, text="Stop Keyboard", command=self.stop_keyboard,
                   width=22).grid(row=2, column=1, padx=2, pady=2)

        # row 3
        ttk.Button(btn_frame, text="Start ONNX Keyboard Policy",
                   command=self.start_onnx_keyboard,
                   width=22).grid(row=3, column=0, padx=2, pady=2)
        ttk.Button(btn_frame, text="Start ONNX Fixed Policy",
                   command=self.start_onnx_dryrun,
                   width=22).grid(row=3, column=1, padx=2, pady=2)

        # row 4
        ttk.Button(btn_frame, text="Stop ONNX Policy", command=self.stop_onnx,
                   width=22).grid(row=4, column=0, padx=2, pady=2)
        ttk.Button(btn_frame, text="Stop ALL", command=self.stop_all,
                   width=22).grid(row=4, column=1, padx=2, pady=2)

        ttk.Separator(btn_frame, orient=tk.HORIZONTAL).grid(
            row=5, column=0, columnspan=2, sticky="ew", pady=8)

        # row 6 — check buttons
        ttk.Label(btn_frame, text="Diagnostics", font=("", 12, "bold")).grid(
            row=6, column=0, columnspan=2, pady=(0, 4), sticky="w")
        ttk.Button(btn_frame, text="Check /imu freq (5s)",
                   command=self.check_imu_hz,
                   width=22).grid(row=7, column=0, padx=2, pady=2)
        ttk.Button(btn_frame, text="Check /rl_cmd (5s)",
                   command=self.check_rl_cmd,
                   width=22).grid(row=7, column=1, padx=2, pady=2)

        # -- middle frame: status --
        status_frame = ttk.LabelFrame(self.root, text="Status", padding=8)
        status_frame.pack(fill=tk.X, padx=10, pady=(6, 0))

        self.status_vars = {}
        for i, (key, label) in enumerate([
            ("imu", "IMU"), ("keyboard", "Keyboard"),
            ("onnx", "ONNX Policy"),
        ]):
            ttk.Label(status_frame, text=f"{label}:").grid(
                row=0, column=i * 2, sticky="e", padx=(4, 2))
            self.status_vars[key] = tk.StringVar(value="STOPPED")
            lbl = ttk.Label(status_frame, textvariable=self.status_vars[key],
                            foreground="red")
            lbl.grid(row=0, column=i * 2 + 1, sticky="w", padx=(0, 12))

        # -- bottom frame: log --
        log_frame = ttk.LabelFrame(self.root, text="Log", padding=4)
        log_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=6)

        self.log_area = scrolledtext.ScrolledText(
            log_frame, height=18, state=tk.DISABLED, wrap=tk.WORD,
            font=("Courier", 9))
        self.log_area.pack(fill=tk.BOTH, expand=True)

    # ==================================================================
    #  Helpers
    # ==================================================================
    def log(self, text):
        self.log_area.configure(state=tk.NORMAL)
        self.log_area.insert(tk.END, text + "\n")
        self.log_area.see(tk.END)
        self.log_area.configure(state=tk.DISABLED)

    def set_status(self, key, running):
        if running:
            self.status_vars[key].set("RUNNING")
            # find the label widget to change colour
            for child in self.root.winfo_children():
                pass  # simple approach: colour handled below
        else:
            self.status_vars[key].set("STOPPED")

    def _launch(self, key, cmd, tag):
        """Launch a persistent node."""
        if self.procs[key] is not None:
            self.log(f"[{tag}] already running, stop it first.")
            return

        self.log(f"[{tag}] starting...")
        try:
            proc = subprocess.Popen(
                ["bash", "-c", cmd],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1, preexec_fn=subprocess.Popen
            )
            self.procs[key] = proc
            self.set_status(key, True)
            # Colour the status label green
            self._colour_status(key, "green")
            # Start reader thread
            t = threading.Thread(target=self._reader, args=(proc, tag),
                                 daemon=True)
            t.start()
            self.log(f"[{tag}] pid={proc.pid} started.")
        except Exception as e:
            self.log(f"[{tag}] ERROR: {e}")

    def _launch_transient(self, cmd, tag):
        """Launch a short-lived command, log its output, then auto-clean."""
        if self.procs["check"] is not None:
            self.log(f"[{tag}] check already running.")
            return

        self.log(f"[{tag}] running (5s timeout)...")
        try:
            proc = subprocess.Popen(
                ["bash", "-c", cmd],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1)
            self.procs["check"] = proc
            t = threading.Thread(target=self._reader_transient,
                                 args=(proc, tag), daemon=True)
            t.start()
        except Exception as e:
            self.log(f"[{tag}] ERROR: {e}")

    def _stop(self, key, tag):
        """Stop a persistent node gracefully."""
        proc = self.procs.get(key)
        if proc is None or proc.poll() is not None:
            self.log(f"[{tag}] not running.")
            self.procs[key] = None
            self.set_status(key, False)
            self._colour_status(key, "red")
            return

        self.log(f"[{tag}] stopping (SIGINT)...")
        try:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.log(f"[{tag}] SIGINT timeout, sending SIGTERM...")
                proc.terminate()
                try:
                    proc.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    self.log(f"[{tag}] SIGTERM timeout, sending SIGKILL...")
                    proc.kill()
                    proc.wait()
        except Exception as e:
            self.log(f"[{tag}] stop error: {e}")

        self.procs[key] = None
        self.set_status(key, False)
        self._colour_status(key, "red")
        self.log(f"[{tag}] stopped.")

    def _reader(self, proc, tag):
        """Read lines from persistent process stdout and log them."""
        try:
            for line in proc.stdout:
                line = line.rstrip()
                if line:
                    self.log(f"[{tag}] {line}")
        except Exception:
            pass

    def _reader_transient(self, proc, tag):
        """Read lines from transient process, cleanup when done."""
        try:
            for line in proc.stdout:
                line = line.rstrip()
                if line:
                    self.log(f"[{tag}] {line}")
        except Exception:
            pass
        finally:
            self.procs["check"] = None
            self.log(f"[{tag}] done.")

    def _colour_status(self, key, colour):
        """Brute-force colour update for the status label."""
        # Walk children to find our label — simple re-grid approach
        pass  # ttk.Label doesn't support fg directly; status is text-only

    # ==================================================================
    #  Start / stop actions
    # ==================================================================
    def start_imu(self):
        self._launch("imu", CMD_IMU, "IMU")

    def stop_imu(self):
        self._stop("imu", "IMU")

    def start_keyboard(self):
        self._launch("keyboard", CMD_KEYBOARD, "Keyboard")

    def stop_keyboard(self):
        self._stop("keyboard", "Keyboard")

    def start_onnx_keyboard(self):
        if self.onnx_active is not None:
            self.log("[ONNX] Another ONNX policy is running. Stop it first.")
            return
        self._launch("onnx", CMD_ONNX_KEYBOARD, "ONNX-keyboard")
        self.onnx_active = "keyboard"

    def start_onnx_dryrun(self):
        if self.onnx_active is not None:
            self.log("[ONNX] Another ONNX policy is running. Stop it first.")
            return
        self._launch("onnx", CMD_ONNX_DRYRUN, "ONNX-dryrun")
        self.onnx_active = "dryrun"

    def stop_onnx(self):
        self._stop("onnx", "ONNX")
        self.onnx_active = None

    def stop_all(self):
        self.log("=== Stopping all nodes ===")
        self.stop_onnx()
        self.stop_keyboard()
        self.stop_imu()
        self.log("=== All stopped ===")

    def check_imu_hz(self):
        self._launch_transient(CMD_IMU_HZ, "imu-hz")

    def check_rl_cmd(self):
        self._launch_transient(CMD_RL_CMD_ECHO, "rl-cmd-echo")

    def on_close(self):
        self.log("Window closed, stopping all...")
        self.stop_all()
        self.root.destroy()


def main():
    root = tk.Tk()
    RobotControlPanel(root)
    root.mainloop()


if __name__ == "__main__":
    main()
