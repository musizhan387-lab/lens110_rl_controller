#!/usr/bin/env python3
"""
LENS110 Robot Web Control Panel — Flask backend.
Usage:  sudo -E python3 tools/web_panel/app.py
"""

import atexit
import os
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from flask import Flask, jsonify, render_template, request

# ---- paths ----
ROS2_SETUP  = "/opt/ros/humble/setup.bash"
WS_SETUP    = "/home/lens/lens110_rl_controller/install/setup.bash"
ENV_PREFIX  = f"source {ROS2_SETUP} && source {WS_SETUP} && export ROS_DOMAIN_ID=0 && export ROS_LOCALHOST_ONLY=0 && "

CMD_IMU             = ENV_PREFIX + "ros2 launch lens110_rl_controller imu_yis320.launch.py"
CMD_KEYBOARD        = ENV_PREFIX + "ros2 run lens110_rl_controller keyboard_rl_cmd_node"
CMD_ONNX_KEYBOARD   = ENV_PREFIX + "ros2 run lens110_rl_controller onnx_keyboard_node"
CMD_ONNX_DRYRUN     = ENV_PREFIX + "ros2 run lens110_rl_controller onnx_dryrun_node"
CMD_IMU_HZ          = ENV_PREFIX + "timeout 5 ros2 topic hz /imu"
CMD_RL_CMD_ECHO     = ENV_PREFIX + "timeout 5 ros2 topic echo /rl_cmd"
CMD_RL_CMD_ONCE     = ENV_PREFIX + "timeout 3 ros2 topic echo /rl_cmd --once"
CMD_RL_CMD_ZERO     = ENV_PREFIX + "ros2 topic pub -1 /rl_cmd geometry_msgs/msg/Twist '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'"
# Burst: publish zero cmd 8 times at 50ms intervals so /rl_cmd is reliably received
CMD_RL_CMD_ZERO_BURST = (
    ENV_PREFIX
    + "for i in $(seq 1 8); do "
    + "ros2 topic pub -1 /rl_cmd geometry_msgs/msg/Twist "
    + "'{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' "
    + "2>/dev/null; sleep 0.05; done && echo 'ZERO_BURST_DONE'"
)
CMD_NODE_STATUS     = ENV_PREFIX + "echo '=== node list ===' && ros2 node list 2>&1; echo '=== topic list ===' && ros2 topic list 2>&1; echo '=== /imu info ===' && ros2 topic info /imu -v 2>&1; echo '=== /rl_cmd info ===' && ros2 topic info /rl_cmd -v 2>&1"

# ---- globals ----
app = Flask(__name__)
procs = {"imu": None, "keyboard": None, "onnx": None, "check": None}
onnx_active = None  # "keyboard" | "dryrun" | None
# cached result of last /rl_cmd snapshot
last_rl_cmd = {"vx": 0.0, "vy": 0.0, "dyaw": 0.0, "ts": "", "stale": True}
log_buffer = deque(maxlen=300)
log_lock = threading.Lock()

def append_log(line):
    ts = time.strftime("%H:%M:%S")
    with log_lock:
        log_buffer.append(f"[{ts}] {line}")

# ======================================================================
def launch_proc(key, cmd):
    global onnx_active
    if procs.get(key) is not None and procs[key].poll() is None:
        return False, f"{key} is already running"
    try:
        # start_new_session=True → new process group → we can kill the
        # entire tree (bash + ros2 + C++ node) with a single killpg.
        # stdin=PIPE for keyboard-like nodes so the web frontend can
        # forward browser keystrokes into the subprocess.
        kwargs = dict(
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1, start_new_session=True)
        if key == "keyboard":
            kwargs["stdin"] = subprocess.PIPE
        proc = subprocess.Popen(
            ["bash", "-c", cmd], **kwargs)
        procs[key] = proc
        t = threading.Thread(target=reader_thread, args=(proc,), daemon=True)
        t.start()
        append_log(f"[{key}] started pid={proc.pid}")
        return True, f"{key} started"
    except Exception as e:
        return False, str(e)

def stop_proc(key, grace=2):
    proc = procs.get(key)
    if proc is None or proc.poll() is not None:
        procs[key] = None
        return False, f"{key} not running"
    try:
        # kill the whole process group so ros2 + C++ node also get the signal
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGINT)
        try:
            proc.wait(timeout=grace)
        except subprocess.TimeoutExpired:
            append_log(f"[{key}] SIGINT timeout, sending SIGTERM...")
            os.killpg(pgid, signal.SIGTERM)
            try:
                proc.wait(timeout=1)
            except subprocess.TimeoutExpired:
                append_log(f"[{key}] SIGTERM timeout, sending SIGKILL...")
                os.killpg(pgid, signal.SIGKILL)
                proc.wait()
    except ProcessLookupError:
        pass  # already dead
    except Exception as e:
        append_log(f"[{key}] stop error: {e}")
    procs[key] = None
    append_log(f"[{key}] stopped")
    return True, f"{key} stopped"

def force_kill_proc(key):
    """Immediately SIGKILL a process (no graceful shutdown)."""
    proc = procs.get(key)
    if proc is None or proc.poll() is not None:
        procs[key] = None
        return False, f"{key} not running"
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGKILL)
        proc.wait(timeout=2)
    except ProcessLookupError:
        pass
    except subprocess.TimeoutExpired:
        append_log(f"[{key}] SIGKILL timed out after 2s")
    except Exception as e:
        append_log(f"[{key}] force kill error: {e}")
    procs[key] = None
    append_log(f"[{key}] force-killed")
    return True, f"{key} force-killed"


def reader_thread(proc):
    try:
        for line in proc.stdout:
            line = line.rstrip()
            if line:
                append_log(line)
    except Exception:
        pass

def cleanup_all():
    for key in list(procs.keys()):
        if procs.get(key) and procs[key].poll() is None:
            stop_proc(key, grace=1)

atexit.register(cleanup_all)
signal.signal(signal.SIGINT,  lambda s,f: (cleanup_all(), sys.exit(0)))
signal.signal(signal.SIGTERM, lambda s,f: (cleanup_all(), sys.exit(0)))

# ======================================================================
#  Routes
# ======================================================================
@app.route("/")
def index():
    return render_template("index.html")

@app.route("/status")
def status():
    def proc_state(key):
        """Return (running: bool, state: 'running'|'stopped'|'error')."""
        p = procs.get(key)
        if p is None:
            return False, "stopped"
        rc = p.poll()
        if rc is None:
            return True, "running"
        # process exited — was it clean or a crash?
        if rc == 0 or rc < 0:
            # 0 = clean exit, negative = killed by signal (SIGINT=-2, SIGKILL=-9, SIGTERM=-15)
            return False, "stopped"
        else:
            # positive return code = error
            return False, "error"

    imu_r, imu_s = proc_state("imu")
    kb_r, kb_s = proc_state("keyboard")
    onnx_r, onnx_s = proc_state("onnx")

    return jsonify({
        "imu":      imu_r,
        "imu_state": imu_s,
        "keyboard": kb_r,
        "keyboard_state": kb_s,
        "onnx":     onnx_r,
        "onnx_state": onnx_s,
        "onnx_active": onnx_active or "none",
        "last_rl_cmd": last_rl_cmd,
    })

@app.route("/log")
def get_log():
    with log_lock:
        return jsonify(list(log_buffer))

@app.route("/start/<node>", methods=["POST"])
def start_node(node):
    global onnx_active
    if node == "imu":
        ok, msg = launch_proc("imu", CMD_IMU)
    elif node == "keyboard":
        ok, msg = launch_proc("keyboard", CMD_KEYBOARD)
    elif node == "onnx_keyboard":
        if onnx_active is not None:
            return jsonify({"ok": False, "msg": "Another ONNX policy is running. Stop it first."})
        ok, msg = launch_proc("onnx", CMD_ONNX_KEYBOARD)
        if ok:
            onnx_active = "keyboard"
    elif node == "onnx_dryrun":
        if onnx_active is not None:
            return jsonify({"ok": False, "msg": "Another ONNX policy is running. Stop it first."})
        ok, msg = launch_proc("onnx", CMD_ONNX_DRYRUN)
        if ok:
            onnx_active = "dryrun"
    else:
        return jsonify({"ok": False, "msg": f"unknown node: {node}"})
    return jsonify({"ok": ok, "msg": msg})

@app.route("/stop/<node>", methods=["POST"])
def stop_node(node):
    global onnx_active
    if node == "imu":
        ok, msg = stop_proc("imu")
    elif node == "keyboard":
        ok, msg = stop_proc("keyboard")
    elif node == "onnx":
        ok, msg = stop_proc("onnx")
        onnx_active = None
    else:
        return jsonify({"ok": False, "msg": f"unknown node: {node}"})
    return jsonify({"ok": ok, "msg": msg})


@app.route("/stop/safe", methods=["POST"])
def safe_stop():
    """
    Soft shutdown: stop motion commands gracefully without disabling motors.

    Old order (problematic):
      1. pub zero /rl_cmd once → 2. sleep 0.5s → 3. stop onnx (→ disableMotor!)
         → 4. stop keyboard → 5. stop imu

    New order:
      1. Burst-publish zero /rl_cmd 8× at 50 ms intervals
      2. Wait 1.0 s for ONNX policy to settle into PD hold
      3. Stop keyboard node (no more velocity input)
      4. ONNX + IMU keep running — motors stay enabled, robot held by PD
      5. Do NOT disable motors

    The robot will hold its current/default pose via the running policy's
    walk/stand PD controller with zero velocity command.
    """
    global onnx_active
    append_log("=== SAFE STOP (soft shutdown) ===")
    steps = []

    # ── 1. Burst-publish zero velocity ──────────────────────────────
    append_log("[safe-stop] burst-publishing zero /rl_cmd (8×, 50ms apart) ...")
    try:
        pub = subprocess.run(
            ["bash", "-c", CMD_RL_CMD_ZERO_BURST],
            capture_output=True, text=True, timeout=10)
        if pub.returncode == 0 and "ZERO_BURST_DONE" in pub.stdout:
            steps.append("zero /rl_cmd burst OK")
            append_log("[safe-stop] zero /rl_cmd burst published OK")
        else:
            steps.append("zero /rl_cmd burst FAILED")
            append_log(f"[safe-stop] zero /rl_cmd burst FAILED: {pub.stderr.strip()[:200]}")
    except subprocess.TimeoutExpired:
        steps.append("zero /rl_cmd burst TIMEOUT")
        append_log("[safe-stop] zero /rl_cmd burst TIMEOUT")
    except Exception as e:
        steps.append(f"zero /rl_cmd burst error: {e}")
        append_log(f"[safe-stop] zero /rl_cmd burst error: {e}")

    # ── 2. Wait for policy to settle ───────────────────────────────
    append_log("[safe-stop] waiting 1.0s for policy to settle into PD hold ...")
    time.sleep(1.0)
    steps.append("policy settle wait 1s")
    append_log("[safe-stop] policy settle wait complete")

    # ── 3. Stop keyboard node ──────────────────────────────────────
    append_log("[safe-stop] stopping keyboard node ...")
    stop_proc("keyboard")
    steps.append("keyboard stopped")
    append_log("[safe-stop] keyboard node stopped")

    # ── 4. Motors remain enabled ───────────────────────────────────
    # ONNX + IMU are intentionally left running so the PD controller
    # keeps holding the robot.  Killing the ONNX node would trigger
    # motor.disableMotor() in its cleanup path.
    steps.append("motors remain ENABLED (ONNX+IMU still running)")
    append_log("[safe-stop] motors NOT disabled — ONNX+IMU still running")
    append_log("[safe-stop] robot held by policy PD (zero velocity cmd)")

    append_log("=== SAFE STOP complete (motors still enabled) ===")
    return jsonify({"ok": True, "msg": "Safe stop: " + " → ".join(steps)})


@app.route("/disable_motors", methods=["POST"])
def disable_motors():
    """
    Actually disable joint torque by stopping the ONNX policy node.
    WARNING: this removes all joint torque — robot must be supported!

    Stopping the ONNX node triggers motor.disableMotor() in its cleanup,
    which disables all leg joint motors.
    """
    global onnx_active
    append_log("=== DISABLE MOTORS ===")
    append_log("[disable-motors] WARNING: joint torque will be removed!")
    steps = []

    # TODO: Ideally we would run a dedicated hold-current node for 2-3s
    # before disabling, or ramp torques down gradually.  For now we rely
    # on the user to support the robot before calling this endpoint.

    # Stop ONNX policy → cleanup path calls motor.disableMotor()
    ok, msg = stop_proc("onnx")
    onnx_active = None
    steps.append(f"onnx stopped: {msg}")
    append_log(f"[disable-motors] onnx node stopped: {msg}")

    append_log("[disable-motors] motors should now be DISABLED")
    append_log("=== DISABLE MOTORS complete ===")
    return jsonify({"ok": ok, "msg": "Disable motors: " + " → ".join(steps)})


@app.route("/stop/force", methods=["POST"])
def force_stop():
    """
    EMERGENCY force kill: immediately SIGKILL all processes.
    This is a last-resort measure — motors may lose torque abruptly.
    Prefer Safe Stop for normal shutdown.
    """
    global onnx_active
    append_log("=== ⚠️ FORCE KILL (EMERGENCY) ⚠️ ===")
    append_log("[force-kill] EMERGENCY: SIGKILL all processes immediately")
    append_log("[force-kill] WARNING: motors may lose torque abruptly!")
    steps = []

    force_kill_proc("onnx"); onnx_active = None
    steps.append("onnx force-killed")
    append_log("[force-kill] onnx force-killed (motors may be disabled)")

    force_kill_proc("keyboard")
    steps.append("keyboard force-killed")
    append_log("[force-kill] keyboard force-killed")

    force_kill_proc("imu")
    steps.append("imu force-killed")
    append_log("[force-kill] imu force-killed")

    # Also kill any running check
    if procs.get("check") and procs["check"].poll() is None:
        force_kill_proc("check")
        steps.append("check force-killed")

    append_log("=== ⚠️ FORCE KILL complete ⚠️ ===")
    return jsonify({"ok": True, "msg": "EMERGENCY Force kill: " + " → ".join(steps)})

@app.route("/check/<what>", methods=["POST"])
def check_topic(what):
    if what == "imu_hz":
        cmd = CMD_IMU_HZ
    elif what == "rl_cmd":
        cmd = CMD_RL_CMD_ECHO
    elif what == "rl_cmd_once":
        # lightweight one-shot snapshot — parsed for status bar
        cmd = CMD_RL_CMD_ONCE
    elif what == "status":
        cmd = CMD_NODE_STATUS
    else:
        return jsonify({"ok": False, "msg": f"unknown check: {what}"})

    if procs.get("check") and procs["check"].poll() is None:
        return jsonify({"ok": False, "msg": "A check is already running"})

    try:
        proc = subprocess.Popen(
            ["bash", "-c", cmd],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1)
        procs["check"] = proc
        append_log(f"[check/{what}] running...")

        if what == "rl_cmd_once":
            # Run synchronously (short-lived) and parse result
            def parse_rl_cmd_once(p):
                global last_rl_cmd
                output_lines = []
                try:
                    for line in p.stdout:
                        line = line.rstrip()
                        if line:
                            output_lines.append(line)
                except Exception:
                    pass
                finally:
                    procs["check"] = None
                    append_log(f"[check/rl_cmd_once] done.")
                # Parse YAML-like Twist output
                parsed = _parse_twist_echo(output_lines)
                if parsed:
                    last_rl_cmd = {
                        "vx": parsed["vx"], "vy": parsed["vy"], "dyaw": parsed["dyaw"],
                        "ts": time.strftime("%H:%M:%S"), "stale": False,
                    }
                    append_log(f"[check/rl_cmd_once] vx={parsed['vx']:.3f} vy={parsed['vy']:.3f} dyaw={parsed['dyaw']:.3f}")
                else:
                    last_rl_cmd["stale"] = True
                    append_log("[check/rl_cmd_once] no message received (topic may be idle)")

            t = threading.Thread(target=parse_rl_cmd_once, args=(proc,), daemon=True)
        else:
            def read_and_cleanup(p, tag):
                try:
                    for line in p.stdout:
                        line = line.rstrip()
                        if line:
                            append_log(line)
                except Exception:
                    pass
                finally:
                    procs["check"] = None
                    append_log(f"[check/{tag}] done.")

            t = threading.Thread(target=read_and_cleanup,
                                 args=(proc, what), daemon=True)
        t.start()
    except Exception as e:
        return jsonify({"ok": False, "msg": str(e)})
    return jsonify({"ok": True, "msg": f"check/{what} started"})


def _parse_twist_echo(lines):
    """Parse ros2 topic echo --once Twist output into {vx, vy, dyaw} dict.
    Returns None if parsing fails (e.g. no message received).

    Expected YAML-like format:
      linear:
        x: 0.1
        y: 0.0
        z: 0.0
      angular:
        x: 0.0
        y: 0.0
        z: 0.3
    """
    import re
    text = "\n".join(lines)
    lx = re.search(r"linear:\s*\n\s*x:\s*([-\d.e+-]+)", text)
    ly = re.search(r"linear:[\s\S]*?\n\s*y:\s*([-\d.e+-]+)", text)
    az = re.search(r"angular:[\s\S]*?\n\s*z:\s*([-\d.e+-]+)", text)
    if lx and ly and az:
        try:
            return {
                "vx": float(lx.group(1)),
                "vy": float(ly.group(1)),
                "dyaw": float(az.group(1)),
            }
        except ValueError:
            pass
    return None


@app.route("/keypress", methods=["POST"])
def keypress():
    """Forward a keystroke from the browser into the keyboard node's stdin."""
    kb_proc = procs.get("keyboard")
    if kb_proc is None or kb_proc.poll() is not None:
        return jsonify({"ok": False, "msg": "keyboard node not running"})
    if kb_proc.stdin is None:
        return jsonify({"ok": False, "msg": "keyboard stdin not available"})
    try:
        data = request.get_json(force=True)
        char = data.get("key", "")
        if len(char) != 1:
            return jsonify({"ok": False, "msg": "expected single character"})
        kb_proc.stdin.write(char)
        kb_proc.stdin.flush()
    except (BrokenPipeError, OSError) as e:
        return jsonify({"ok": False, "msg": f"write failed: {e}"})
    return jsonify({"ok": True, "msg": f"key '{char}' sent"})


if __name__ == "__main__":
    print("\n  LENS110 Web Control Panel")
    print("  http://0.0.0.0:8080\n")
    app.run(host="0.0.0.0", port=8080, debug=False)
