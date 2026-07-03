#!/usr/bin/env python3
"""Minimal MuJoCo + ONNXRuntime closed loop for the L110 humanoid policy."""

from __future__ import annotations

import argparse
import math
import sys
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import mujoco
import numpy as np


# ----------------------------- User-editable knobs -----------------------------

MJCF_PATH = Path("mjcf/mjmodel.xml")
ONNX_PATH = Path("L110_policy_0101.onnx")
YAML_PATH = Path("robot_humanoid_lens110_config.yaml")

ENABLE_VIEWER = True
DRY_RUN_POLICY = False
LOCK_TORSO_YAW = True
TORSO_YAW_TARGET = 0.0
TORSO_YAW_KP = 100.0
TORSO_YAW_KD = 5.0
TORSO_YAW_TAU_LIMIT = 36.0

CONTROLLED_JOINT_NAMES = [
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_upper_joint",
    "left_ankle_lower_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_upper_joint",
    "right_ankle_lower_joint",
]
CONTROLLED_ACTUATOR_NAMES: list[str] | None = None
DEFAULT_TAU_LIMIT = np.array(
    [80, 80, 36, 80, 36, 36, 80, 80, 36, 80, 36, 36],
    dtype=np.float32,
)

frame_stack_order = "oldest_first"  # "oldest_first" / "newest_first"
static_stand_value = 1.0
use_body_frame_omega = True
euler_order = "roll_pitch_yaw"
warmup_pd_time = 2.0
POLICY_DT_OVERRIDE: float | None = None

command_vx = 0.5
command_vy = 0.0
command_dyaw = 0.0

max_roll_pitch_stop_threshold = 0.8
max_sim_time = 40.0
debug_print_interval = 0.2


SINGLE_OBS_DIM = 48
ACTION_DIM = 12


@dataclass
class ObsScales:
    lin_vel: float
    ang_vel: float
    dof_pos: float
    dof_vel: float


@dataclass
class PDConfig:
    default_dof_pos: np.ndarray
    kp: np.ndarray
    kd: np.ndarray
    default_dof_pos_source: str
    kp_source: str
    kd_source: str


@dataclass
class RuntimeConfig:
    stand: PDConfig
    walk: PDConfig
    tau_limit: np.ndarray
    action_scale: float
    clip_actions: float
    clip_observations: float
    obs_scales: ObsScales
    policy_dt: float
    yaml_frame_stack: int | None
    yaml_num_single_obs: int | None
    yaml_num_observations: int | None
    decimation: int | None
    cycle_time: float


@dataclass
class Command:
    vx: float
    vy: float
    dyaw: float
    static_stand: float


class ConfigError(RuntimeError):
    pass


def resolve_path(path: Path) -> Path:
    if path.exists():
        return path
    nested = Path("model_humanoid_lens110") / path
    if nested.exists():
        print(f"[path] {path} not found, using {nested}")
        return nested
    raise FileNotFoundError(f"File not found: {path} or {nested}")


def simple_yaml_load(path: Path) -> dict[str, Any]:
    """Small fallback parser for simple indented YAML maps used by this config."""
    root: dict[str, Any] = {}
    stack: list[tuple[int, dict[str, Any]]] = [(-1, root)]

    def parse_scalar(text: str) -> Any:
        text = text.strip()
        if not text:
            return {}
        if text[0:1] in {"'", '"'} and text[-1:] == text[0]:
            return text[1:-1]
        lowered = text.lower()
        if lowered in {"true", "false"}:
            return lowered == "true"
        try:
            if any(c in text for c in ".eE"):
                return float(text)
            return int(text)
        except ValueError:
            return text

    for lineno, raw_line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        line = raw_line.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip(" "))
        stripped = line.strip()
        if ":" not in stripped:
            raise ConfigError(f"Cannot parse YAML line {lineno}: {raw_line}")
        key_text, value_text = stripped.split(":", 1)
        key: str | int = key_text.strip()
        if key.isdigit():
            key = int(key)
        value = parse_scalar(value_text)
        while stack and indent <= stack[-1][0]:
            stack.pop()
        parent = stack[-1][1]
        parent[key] = value
        if isinstance(value, dict):
            stack.append((indent, value))
    return root


def load_yaml(path: Path) -> dict[str, Any]:
    try:
        import yaml  # type: ignore

        with path.open("r", encoding="utf-8") as f:
            data = yaml.safe_load(f)
    except ModuleNotFoundError:
        print("[warn] PyYAML is not installed; using a limited YAML parser fallback.")
        data = simple_yaml_load(path)
    if not isinstance(data, dict):
        raise ConfigError(f"YAML root must be a mapping: {path}")
    return data


def nested_get(data: dict[str, Any], paths: list[tuple[str, ...]], required_name: str) -> Any:
    for path in paths:
        cur: Any = data
        ok = True
        for key in path:
            if isinstance(cur, dict) and key in cur:
                cur = cur[key]
            else:
                ok = False
                break
        if ok:
            return cur
    candidates = [".".join(p) for p in paths]
    raise ConfigError(f"Missing required config field for {required_name}. Tried: {candidates}")


def format_path(prefix: tuple[str, ...], path: tuple[str, ...]) -> str:
    return ".".join(prefix + path)


def nested_get_with_path(
    data: dict[str, Any],
    paths: list[tuple[str, ...]],
    required_name: str,
    prefix: tuple[str, ...] = (),
) -> tuple[Any, str]:
    for path in paths:
        cur: Any = data
        ok = True
        for key in path:
            if isinstance(cur, dict) and key in cur:
                cur = cur[key]
            else:
                ok = False
                break
        if ok:
            return cur, format_path(prefix, path)
    candidates = [format_path(prefix, p) for p in paths]
    raise ConfigError(f"Missing required config field for {required_name}. Tried: {candidates}")


def nested_get_optional(data: dict[str, Any], paths: list[tuple[str, ...]]) -> Any | None:
    for path in paths:
        cur: Any = data
        ok = True
        for key in path:
            if isinstance(cur, dict) and key in cur:
                cur = cur[key]
            else:
                ok = False
                break
        if ok:
            return cur
    return None


def values_by_joint(raw: Any, joint_names: list[str], field_name: str) -> np.ndarray:
    if isinstance(raw, dict):
        missing = [name for name in joint_names if name not in raw]
        if missing:
            raise ConfigError(f"{field_name} is missing joints: {missing}")
        return np.array([float(raw[name]) for name in joint_names], dtype=np.float32)
    if isinstance(raw, (list, tuple)):
        if len(raw) < len(joint_names):
            raise ConfigError(f"{field_name} has {len(raw)} values, need {len(joint_names)}")
        return np.array(raw[: len(joint_names)], dtype=np.float32)
    raise ConfigError(f"{field_name} must be a mapping or list, got {type(raw).__name__}")


def load_pd_config(
    root: dict[str, Any],
    root_prefix: tuple[str, ...],
    joint_names: list[str],
    profile: str,
) -> PDConfig:
    default_key = "stand_joint_angle" if profile == "stand" else "default_joint_angle"
    default_raw, default_source = nested_get_with_path(
        root,
        [("init_state", default_key)],
        f"{profile}_default_q",
        root_prefix,
    )
    kp_raw, kp_source = nested_get_with_path(
        root,
        [("control", profile, "stiffness")],
        f"{profile}_kp/stiffness",
        root_prefix,
    )
    kd_raw, kd_source = nested_get_with_path(
        root,
        [("control", profile, "damping")],
        f"{profile}_kd/damping",
        root_prefix,
    )
    return PDConfig(
        default_dof_pos=values_by_joint(default_raw, joint_names, f"{profile}_default_q"),
        kp=values_by_joint(kp_raw, joint_names, f"{profile}_kp"),
        kd=values_by_joint(kd_raw, joint_names, f"{profile}_kd"),
        default_dof_pos_source=default_source,
        kp_source=kp_source,
        kd_source=kd_source,
    )


def load_runtime_config(data: dict[str, Any], joint_names: list[str]) -> RuntimeConfig:
    if "robot_humanoid_config" in data:
        root = data["robot_humanoid_config"]
        root_prefix = ("robot_humanoid_config",)
    else:
        root = data
        root_prefix = ()

    stand_pd = load_pd_config(root, root_prefix, joint_names, "stand")
    walk_pd = load_pd_config(root, root_prefix, joint_names, "walk")
    tau_raw = nested_get_optional(
        root,
        [
            ("control", "walk", "tau_limit"),
            ("control", "walk", "tau_limits"),
            ("control", "walk", "torque_limits"),
            ("control", "tau_limit"),
            ("control", "tau_limits"),
            ("control", "torque_limits"),
            ("tau_limit",),
            ("tau_limits",),
            ("torque_limits",),
        ],
    )
    if tau_raw is None:
        if len(joint_names) != len(DEFAULT_TAU_LIMIT):
            raise ConfigError(
                f"YAML tau_limit is missing and DEFAULT_TAU_LIMIT has {len(DEFAULT_TAU_LIMIT)} values, "
                f"but {len(joint_names)} controlled joints are configured."
            )
        print("[warn] YAML tau_limit not found; using DEFAULT_TAU_LIMIT from motor tor_upper table.")
        tau_limit = DEFAULT_TAU_LIMIT.copy()
    else:
        tau_limit = values_by_joint(tau_raw, joint_names, "tau_limit")

    action_scale = float(nested_get(root, [("control", "action_scale"), ("action_scale",)], "action_scale"))
    clip_actions = float(
        nested_get(
            root,
            [
                ("normalization", "clip_actions"),
                ("normalization", "clip_scales", "clip_actions"),
                ("clip_actions",),
            ],
            "clip_actions",
        )
    )
    clip_observations = float(
        nested_get(
            root,
            [
                ("normalization", "clip_observations"),
                ("normalization", "clip_scales", "clip_observations"),
                ("clip_observations",),
            ],
            "clip_observations",
        )
    )
    obs_scales_raw = nested_get(root, [("normalization", "obs_scales"), ("obs_scales",)], "obs_scales")
    for key in ("lin_vel", "ang_vel", "dof_pos", "dof_vel"):
        if not isinstance(obs_scales_raw, dict) or key not in obs_scales_raw:
            raise ConfigError(f"Missing required config field for obs_scales.{key}")

    decimation = nested_get_optional(root, [("sim_config", "decimation"), ("control", "decimation"), ("decimation",)])
    policy_dt_raw = nested_get_optional(root, [("sim_config", "dt"), ("control", "policy_dt"), ("policy_dt",)])
    if policy_dt_raw is not None:
        policy_dt = float(policy_dt_raw)
    else:
        control_dt = nested_get_optional(root, [("control", "dt"), ("dt",)])
        if control_dt is None:
            raise ConfigError(
                "Missing required config field for sim_config.dt. Tried: "
                "sim_config.dt, control.policy_dt, policy_dt, or control.dt with decimation"
            )
        if decimation is None:
            raise ConfigError("Found control.dt but no decimation; cannot infer policy_dt safely.")
        policy_dt = float(control_dt) * int(decimation)
        print(
            f"[warn] sim_config.dt not found; inferred policy_dt=control.dt*decimation="
            f"{control_dt}*{int(decimation)}={policy_dt}"
        )
    cycle_time = float(nested_get_optional(root, [("control", "cycle_time"), ("sim_config", "cycle_time"), ("cycle_time",)]) or 1.28)

    yaml_frame_stack = nested_get_optional(root, [("env", "frame_stack"), ("size", "walk", "history_size")])
    yaml_num_single_obs = nested_get_optional(root, [("env", "num_single_obs"), ("size", "walk", "observations_size")])
    yaml_num_observations = nested_get_optional(root, [("env", "num_observations"), ("size", "walk", "input_size")])

    return RuntimeConfig(
        stand=stand_pd,
        walk=walk_pd,
        tau_limit=tau_limit,
        action_scale=action_scale,
        clip_actions=clip_actions,
        clip_observations=clip_observations,
        obs_scales=ObsScales(
            lin_vel=float(obs_scales_raw["lin_vel"]),
            ang_vel=float(obs_scales_raw["ang_vel"]),
            dof_pos=float(obs_scales_raw["dof_pos"]),
            dof_vel=float(obs_scales_raw["dof_vel"]),
        ),
        policy_dt=policy_dt,
        yaml_frame_stack=int(yaml_frame_stack) if yaml_frame_stack is not None else None,
        yaml_num_single_obs=int(yaml_num_single_obs) if yaml_num_single_obs is not None else None,
        yaml_num_observations=int(yaml_num_observations) if yaml_num_observations is not None else None,
        decimation=int(decimation) if decimation is not None else None,
        cycle_time=cycle_time,
    )


def name_or_empty(model: mujoco.MjModel, obj_type: int, idx: int) -> str:
    return mujoco.mj_id2name(model, obj_type, idx) or f"<unnamed:{idx}>"


def print_model_order(model: mujoco.MjModel) -> None:
    print("\n[joints]")
    for i in range(model.njnt):
        print(f"  {i:02d}: {name_or_empty(model, mujoco.mjtObj.mjOBJ_JOINT, i)}")
    print("\n[actuators]")
    for i in range(model.nu):
        print(f"  {i:02d}: {name_or_empty(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)}")
    print("\n[sensors]")
    for i in range(model.nsensor):
        sensor_name = name_or_empty(model, mujoco.mjtObj.mjOBJ_SENSOR, i)
        adr = model.sensor_adr[i]
        dim = model.sensor_dim[i]
        print(f"  {i:02d}: {sensor_name} adr={adr} dim={dim}")


def get_joint_addresses(model: mujoco.MjModel, joint_names: list[str]) -> tuple[np.ndarray, np.ndarray]:
    qpos_adr = []
    qvel_adr = []
    for name in joint_names:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid < 0:
            raise ConfigError(f"Controlled joint not found in MuJoCo model: {name}")
        qpos_adr.append(model.jnt_qposadr[jid])
        qvel_adr.append(model.jnt_dofadr[jid])
    return np.array(qpos_adr, dtype=np.int32), np.array(qvel_adr, dtype=np.int32)


def get_actuator_ids(model: mujoco.MjModel, joint_names: list[str]) -> np.ndarray:
    names = CONTROLLED_ACTUATOR_NAMES if CONTROLLED_ACTUATOR_NAMES is not None else joint_names
    if len(names) != ACTION_DIM:
        raise ConfigError(f"Need {ACTION_DIM} controlled actuators, got {len(names)}")
    ids = []
    for name in names:
        aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
        if aid < 0:
            raise ConfigError(f"Controlled actuator not found in MuJoCo model: {name}")
        ids.append(aid)
    return np.array(ids, dtype=np.int32)


def get_torso_yaw_addresses(model: mujoco.MjModel) -> tuple[int, int, int]:
    joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "torso_yaw_joint")
    if joint_id < 0:
        raise ConfigError("torso_yaw_joint not found in MuJoCo model")
    actuator_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "torso_yaw_joint")
    if actuator_id < 0:
        raise ConfigError("torso_yaw_joint actuator not found in MuJoCo model")
    return int(model.jnt_qposadr[joint_id]), int(model.jnt_dofadr[joint_id]), int(actuator_id)


def compute_torso_yaw_pd(data: mujoco.MjData, qpos_adr: int, qvel_adr: int) -> tuple[float, float, float]:
    torso_q = float(data.qpos[qpos_adr])
    torso_dq = float(data.qvel[qvel_adr])
    if not LOCK_TORSO_YAW:
        return torso_q, torso_dq, 0.0
    tau_torso = TORSO_YAW_KP * (TORSO_YAW_TARGET - torso_q) + TORSO_YAW_KD * (0.0 - torso_dq)
    tau_torso = float(np.clip(tau_torso, -TORSO_YAW_TAU_LIMIT, TORSO_YAW_TAU_LIMIT))
    return torso_q, torso_dq, tau_torso


def quat_to_rpy_wxyz(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return np.array([roll, pitch, yaw], dtype=np.float32)


def get_base_omega_and_euler(model: mujoco.MjModel, data: mujoco.MjData) -> tuple[np.ndarray, np.ndarray]:
    """Return angular velocity and roll/pitch/yaw.

    If ONNX hookup causes abnormal attitude, omega frame convention and eu_ang
    order are primary things to inspect here.
    """
    root_joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "root")
    if root_joint_id < 0:
        raise ConfigError("Freejoint named 'root' not found; cannot read base pose/velocity.")
    qpos_adr = model.jnt_qposadr[root_joint_id]
    qvel_adr = model.jnt_dofadr[root_joint_id]
    quat = data.qpos[qpos_adr + 3 : qpos_adr + 7].copy()
    omega_world = data.qvel[qvel_adr + 3 : qvel_adr + 6].copy()
    if use_body_frame_omega:
        mat = np.zeros(9, dtype=np.float64)
        mujoco.mju_quat2Mat(mat, quat)
        rot = mat.reshape(3, 3)
        omega = rot.T @ omega_world
    else:
        omega = omega_world
    eu_ang = quat_to_rpy_wxyz(quat)
    if euler_order != "roll_pitch_yaw":
        raise ConfigError(f"Unsupported euler_order={euler_order!r}; expected 'roll_pitch_yaw'")
    return omega.astype(np.float32), eu_ang.astype(np.float32)


def build_obs(
    count_phase: int,
    cfg: RuntimeConfig,
    pd_cfg: PDConfig,
    cmd: Command,
    q: np.ndarray,
    dq: np.ndarray,
    action: np.ndarray,
    omega: np.ndarray,
    eu_ang: np.ndarray,
) -> np.ndarray:
    obs = np.zeros((1, SINGLE_OBS_DIM), dtype=np.float32)
    phase_time = count_phase * cfg.policy_dt
    obs[0, 0] = math.sin(2.0 * math.pi * phase_time / cfg.cycle_time)
    obs[0, 1] = math.cos(2.0 * math.pi * phase_time / cfg.cycle_time)
    obs[0, 2] = cmd.vx * cfg.obs_scales.lin_vel
    obs[0, 3] = cmd.vy * cfg.obs_scales.lin_vel
    obs[0, 4] = cmd.dyaw * cfg.obs_scales.ang_vel
    obs[0, 5] = cmd.static_stand
    obs[0, 6:18] = (q[:ACTION_DIM] - pd_cfg.default_dof_pos[:ACTION_DIM]) * cfg.obs_scales.dof_pos
    obs[0, 18:30] = dq[:ACTION_DIM] * cfg.obs_scales.dof_vel
    obs[0, 30:42] = action[:ACTION_DIM]
    obs[0, 42:45] = omega
    obs[0, 45:48] = eu_ang
    return np.clip(obs, -cfg.clip_observations, cfg.clip_observations)


def build_policy_input(hist_obs: deque[np.ndarray], frame_stack: int) -> np.ndarray:
    policy_input = np.zeros((1, frame_stack * SINGLE_OBS_DIM), dtype=np.float32)
    frames = list(hist_obs)
    if frame_stack_order == "newest_first":
        frames = list(reversed(frames))
    elif frame_stack_order != "oldest_first":
        raise ConfigError(f"Unsupported frame_stack_order={frame_stack_order!r}")
    for i in range(frame_stack):
        start = i * SINGLE_OBS_DIM
        policy_input[0, start : start + SINGLE_OBS_DIM] = frames[i][0, :]
    return policy_input


def load_policy(onnx_path: Path) -> tuple[Any, str, int, int]:
    try:
        import onnxruntime as ort  # type: ignore
    except ModuleNotFoundError as exc:
        raise RuntimeError("onnxruntime is required. Install it before running policy inference.") from exc

    policy = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    inputs = policy.get_inputs()
    outputs = policy.get_outputs()
    if len(inputs) != 1:
        raise RuntimeError(f"Expected exactly one ONNX input, got {len(inputs)}")
    if len(outputs) < 1:
        raise RuntimeError("ONNX model has no outputs")

    input_shape = inputs[0].shape
    output_shape = outputs[0].shape
    print("\n[onnx]")
    print(f"  input name: {inputs[0].name}")
    print(f"  input shape: {input_shape}")
    print(f"  output name: {outputs[0].name}")
    print(f"  output shape: {output_shape}")

    input_dim = shape_last_dim(input_shape, "ONNX input")
    output_dim = shape_last_dim(output_shape, "ONNX output")
    if input_dim % SINGLE_OBS_DIM != 0:
        raise RuntimeError(f"ONNX input_dim={input_dim} is not divisible by {SINGLE_OBS_DIM}")
    frame_stack = input_dim // SINGLE_OBS_DIM
    if output_dim != ACTION_DIM:
        raise RuntimeError(f"ONNX output_dim={output_dim}, expected {ACTION_DIM}")
    print(f"  inferred frame_stack: {frame_stack}")
    return policy, inputs[0].name, input_dim, frame_stack


def shape_last_dim(shape: list[Any], label: str) -> int:
    dim = shape[-1]
    if not isinstance(dim, int):
        raise RuntimeError(f"{label} last dimension is dynamic/unknown: {shape}")
    return dim


def warn_yaml_onnx_mismatch(cfg: RuntimeConfig, frame_stack: int, input_dim: int) -> None:
    if cfg.yaml_num_single_obs is not None and cfg.yaml_num_single_obs != SINGLE_OBS_DIM:
        print(f"[warn] YAML num_single_obs={cfg.yaml_num_single_obs}, expected {SINGLE_OBS_DIM}; using {SINGLE_OBS_DIM}.")
    if cfg.yaml_frame_stack is not None and cfg.yaml_frame_stack != frame_stack:
        print(f"[warn] YAML frame_stack={cfg.yaml_frame_stack}, ONNX implies {frame_stack}; using ONNX.")
    if cfg.yaml_num_observations is not None and cfg.yaml_num_observations != input_dim:
        print(f"[warn] YAML num_observations={cfg.yaml_num_observations}, ONNX input_dim={input_dim}; using ONNX.")


def compute_pd(
    q: np.ndarray,
    dq: np.ndarray,
    action: np.ndarray,
    cfg: RuntimeConfig,
    pd_cfg: PDConfig,
) -> tuple[np.ndarray, np.ndarray]:
    action = np.clip(action, -cfg.clip_actions, cfg.clip_actions)
    target_q = pd_cfg.default_dof_pos[:ACTION_DIM] + action[:ACTION_DIM] * cfg.action_scale
    tau = pd_cfg.kp[:ACTION_DIM] * (target_q - q[:ACTION_DIM]) + pd_cfg.kd[:ACTION_DIM] * (0.0 - dq[:ACTION_DIM])
    tau = np.clip(tau, -cfg.tau_limit[:ACTION_DIM], cfg.tau_limit[:ACTION_DIM])
    return target_q.astype(np.float32), tau.astype(np.float32)


def fmt_range(name: str, arr: np.ndarray) -> str:
    return f"{name}=[{float(np.min(arr)):+.4f},{float(np.max(arr)):+.4f}]"


def fmt_vector(arr: np.ndarray) -> str:
    return "[" + ", ".join(f"{float(v):.4g}" for v in arr[:ACTION_DIM]) + "]"


def print_one_pd_config(label: str, pd_cfg: PDConfig) -> None:
    print(f"  {label}_default_q source: {pd_cfg.default_dof_pos_source}")
    print(f"  {label}_kp source: {pd_cfg.kp_source}")
    print(f"  {label}_kd source: {pd_cfg.kd_source}")
    print(f"  {label}_default_q[0:12]: {fmt_vector(pd_cfg.default_dof_pos)}")
    print(f"  {label}_kp[0:12]: {fmt_vector(pd_cfg.kp)}")
    print(f"  {label}_kd[0:12]: {fmt_vector(pd_cfg.kd)}")


def print_pd_config(cfg: RuntimeConfig) -> None:
    print("[control] PD config sources:")
    print_one_pd_config("stand", cfg.stand)
    print_one_pd_config("policy", cfg.walk)


def print_raw_action(raw_action: np.ndarray) -> None:
    print(
        f"[policy] raw_action min/max=[{float(np.min(raw_action)):+.6f},{float(np.max(raw_action)):+.6f}] "
        f"raw_action={fmt_vector(raw_action)}"
    )


def print_debug(
    data: mujoco.MjData,
    mode: str,
    pd_profile: str,
    obs: np.ndarray,
    policy_input: np.ndarray,
    action: np.ndarray,
    target_q: np.ndarray,
    q: np.ndarray,
    dq: np.ndarray,
    tau: np.ndarray,
    torso_q: float,
    torso_dq: float,
    torso_tau: float,
    eu_ang: np.ndarray,
    cmd: Command,
) -> None:
    print(
        f"t={data.time:.3f} mode={mode} pd={pd_profile} "
        f"{fmt_range('obs', obs)} {fmt_range('policy_input', policy_input)} "
        f"{fmt_range('action', action)} {fmt_range('target_q', target_q)} "
        f"{fmt_range('q', q)} {fmt_range('dq', dq)} {fmt_range('tau', tau)} "
        f"base_h={data.qpos[2]:+.4f} "
        f"torso_yaw=(q={torso_q:+.4f},dq={torso_dq:+.4f},tau={torso_tau:+.4f}) "
        f"rpy=({eu_ang[0]:+.4f},{eu_ang[1]:+.4f},{eu_ang[2]:+.4f}) "
        f"phase=({obs[0, 0]:+.4f},{obs[0, 1]:+.4f}) "
        f"cmd=({cmd.vx:+.3f},{cmd.vy:+.3f},{cmd.dyaw:+.3f},{cmd.static_stand:+.1f})"
    )


def set_initial_pose(data: mujoco.MjData, qpos_adr: np.ndarray, pd_cfg: PDConfig) -> None:
    for i, adr in enumerate(qpos_adr):
        data.qpos[adr] = float(pd_cfg.default_dof_pos[i])


def launch_viewer_if_enabled(model: mujoco.MjModel, data: mujoco.MjData) -> Any | None:
    if not ENABLE_VIEWER:
        return None
    try:
        import mujoco.viewer

        viewer = mujoco.viewer.launch_passive(model, data)
        print("[viewer] launched MuJoCo passive viewer")
        return viewer
    except Exception:
        print("viewer launch failed, falling back to headless mode")
        return None


def run(args: argparse.Namespace) -> int:
    mjcf_path = resolve_path(Path(args.mjcf))
    onnx_path = resolve_path(Path(args.onnx))
    yaml_path = resolve_path(Path(args.config))

    model = mujoco.MjModel.from_xml_path(str(mjcf_path))
    data = mujoco.MjData(model)
    print(f"[mujoco] loaded {mjcf_path}")
    print(f"[mujoco] model timestep: {model.opt.timestep}")
    print_model_order(model)

    cfg = load_runtime_config(load_yaml(yaml_path), CONTROLLED_JOINT_NAMES)
    print_pd_config(cfg)
    if POLICY_DT_OVERRIDE is not None:
        print(f"[warn] overriding policy_dt from {cfg.policy_dt} to {POLICY_DT_OVERRIDE}")
        cfg.policy_dt = float(POLICY_DT_OVERRIDE)
    qpos_adr, qvel_adr = get_joint_addresses(model, CONTROLLED_JOINT_NAMES)
    actuator_ids = get_actuator_ids(model, CONTROLLED_JOINT_NAMES)
    torso_qpos_adr, torso_qvel_adr, torso_actuator_id = get_torso_yaw_addresses(model)
    if cfg.decimation is not None:
        decimation = cfg.decimation
    else:
        decimation = max(1, int(round(cfg.policy_dt / model.opt.timestep)))
    actual_policy_dt = decimation * model.opt.timestep
    if not math.isclose(actual_policy_dt, cfg.policy_dt, rel_tol=0.0, abs_tol=1e-6):
        print(f"[warn] cfg policy_dt={cfg.policy_dt} but decimation*timestep={actual_policy_dt}; phase uses cfg policy_dt.")
    print(f"[control] decimation={decimation}, policy_dt={cfg.policy_dt}, action_scale={cfg.action_scale}")
    print(f"[control] DRY_RUN_POLICY={DRY_RUN_POLICY}")
    actuator_names = [name_or_empty(model, mujoco.mjtObj.mjOBJ_ACTUATOR, int(i)) for i in actuator_ids]
    print(f"[control] controlled actuators: {actuator_names}")
    print("[control] tau_limit by actuator:")
    for actuator_name, limit in zip(actuator_names, cfg.tau_limit[:ACTION_DIM]):
        print(f"  {actuator_name}: {float(limit):.1f}")
    print("[control] torso_yaw lock:")
    print(f"  LOCK_TORSO_YAW={LOCK_TORSO_YAW}")
    print(f"  torso_yaw_joint qpos address: {torso_qpos_adr}")
    print(f"  torso_yaw_joint qvel address: {torso_qvel_adr}")
    print(f"  torso actuator index: {torso_actuator_id}")
    print(f"  TORSO_YAW_KP={TORSO_YAW_KP}")
    print(f"  TORSO_YAW_KD={TORSO_YAW_KD}")
    print(f"  TORSO_YAW_TAU_LIMIT={TORSO_YAW_TAU_LIMIT}")

    policy, input_name, input_dim, frame_stack = load_policy(onnx_path)
    warn_yaml_onnx_mismatch(cfg, frame_stack, input_dim)

    set_initial_pose(data, qpos_adr, cfg.stand)
    mujoco.mj_forward(model, data)
    viewer = launch_viewer_if_enabled(model, data)

    cmd = Command(vx=float(args.vx), vy=float(args.vy), dyaw=float(args.dyaw), static_stand=float(args.static_stand))
    action = np.zeros(ACTION_DIM, dtype=np.float32)
    count_phase = 0
    step_count = 0

    q = data.qpos[qpos_adr].astype(np.float32)
    dq = data.qvel[qvel_adr].astype(np.float32)
    omega, eu_ang = get_base_omega_and_euler(model, data)
    init_obs = build_obs(count_phase, cfg, cfg.stand, cmd, q, dq, action, omega, eu_ang)
    hist_obs: deque[np.ndarray] = deque([init_obs.copy() for _ in range(frame_stack)], maxlen=frame_stack)
    policy_input = build_policy_input(hist_obs, frame_stack)
    target_q, tau = compute_pd(q, dq, action, cfg, cfg.stand)
    torso_q, torso_dq, torso_tau = compute_torso_yaw_pd(data, torso_qpos_adr, torso_qvel_adr)

    next_debug_time = 0.0
    viewer_closed = False
    try:
        while data.time < float(args.max_time):
            if viewer is not None and not viewer.is_running():
                viewer_closed = True
                print("\n[viewer] window closed, exiting.")
                break

            if data.time < float(args.warmup):
                mode = "PD warmup"
                pd_profile = "stand"
                active_pd = cfg.stand
            else:
                mode = "ONNX policy"
                pd_profile = "policy/walk"
                active_pd = cfg.walk

            q = data.qpos[qpos_adr].astype(np.float32)
            dq = data.qvel[qvel_adr].astype(np.float32)
            omega, eu_ang = get_base_omega_and_euler(model, data)
            obs = build_obs(count_phase, cfg, active_pd, cmd, q, dq, action, omega, eu_ang)

            if mode == "ONNX policy" and step_count % decimation == 0:
                hist_obs.append(obs.copy())
                policy_input = build_policy_input(hist_obs, frame_stack)
                ort_outs = policy.run(None, {input_name: policy_input})
                raw_action = np.asarray(ort_outs[0][0], dtype=np.float32)
                if raw_action.shape[0] != ACTION_DIM:
                    raise RuntimeError(f"Policy returned action shape {raw_action.shape}, expected ({ACTION_DIM},)")
                print_raw_action(raw_action)
                if DRY_RUN_POLICY:
                    action.fill(0.0)
                else:
                    action = np.clip(raw_action, -cfg.clip_actions, cfg.clip_actions)
                count_phase += 1
                obs = build_obs(count_phase, cfg, active_pd, cmd, q, dq, action, omega, eu_ang)
            elif mode == "PD warmup":
                action.fill(0.0)
                hist_obs.append(obs.copy())
                policy_input = build_policy_input(hist_obs, frame_stack)

            target_q, tau = compute_pd(q, dq, action, cfg, active_pd)
            data.ctrl[actuator_ids] = tau
            torso_q, torso_dq, torso_tau = compute_torso_yaw_pd(data, torso_qpos_adr, torso_qvel_adr)
            if LOCK_TORSO_YAW:
                data.ctrl[torso_actuator_id] = torso_tau

            if data.time + 1e-12 >= next_debug_time:
                print_debug(
                    data,
                    mode,
                    pd_profile,
                    obs,
                    policy_input,
                    action,
                    target_q,
                    q,
                    dq,
                    tau,
                    torso_q,
                    torso_dq,
                    torso_tau,
                    eu_ang,
                    cmd,
                )
                next_debug_time += debug_print_interval

            if abs(float(eu_ang[0])) > max_roll_pitch_stop_threshold or abs(float(eu_ang[1])) > max_roll_pitch_stop_threshold:
                print("\n[stop] roll or pitch exceeded threshold.")
                print(
                    f"last {fmt_range('obs', obs)} {fmt_range('action', action)} "
                    f"{fmt_range('target_q', target_q)} {fmt_range('q', q)} "
                    f"{fmt_range('dq', dq)} {fmt_range('tau', tau)}"
                )
                return 2

            mujoco.mj_step(model, data)
            step_count += 1
            if viewer is not None:
                if viewer.is_running():
                    viewer.sync()
                else:
                    viewer_closed = True
                    print("\n[viewer] window closed, exiting.")
                    break
    finally:
        if viewer is not None:
            viewer.close()

    if not viewer_closed:
        print(f"\n[done] reached max_time={args.max_time}s")
    return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run L110 ONNX policy in MuJoCo.")
    parser.add_argument("--mjcf", default=str(MJCF_PATH))
    parser.add_argument("--onnx", default=str(ONNX_PATH))
    parser.add_argument("--config", default=str(YAML_PATH))
    parser.add_argument("--vx", type=float, default=command_vx)
    parser.add_argument("--vy", type=float, default=command_vy)
    parser.add_argument("--dyaw", type=float, default=command_dyaw)
    parser.add_argument("--static-stand", type=float, default=static_stand_value)
    parser.add_argument("--warmup", type=float, default=warmup_pd_time)
    parser.add_argument("--max-time", type=float, default=max_sim_time)
    return parser.parse_args()


def main() -> int:
    try:
        return run(parse_args())
    except (ConfigError, FileNotFoundError, RuntimeError) as exc:
        print(f"\n[error] {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
