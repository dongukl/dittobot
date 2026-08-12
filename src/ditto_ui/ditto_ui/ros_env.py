"""
ros_env.py

subprocess로 `ros2 run ditto_system <exe>`를 띄울 때 쓰는 셸 환경을 만든다.

값의 우선순위: .runtime/ui_config.json(설정 화면에서 저장) > 프로세스 환경변수 > 기본값.
기본값은 실행명령어.txt / 기존 Dittobot README에서 실제로 쓰던 조합이다. 장비가 바뀌면
설정 화면에서 고치면 되고 코드를 건드릴 필요가 없다.
"""

import json
import os
import shlex
from typing import Any, Dict

from .paths import UI_CONFIG_JSON, WS_ROOT

DEFAULTS: Dict[str, Any] = {
    "ros_distro": "humble",
    "cobot_ws": os.path.expanduser("~/cobot_ws"),
    "ros_domain_id": 78,
    "ros_localhost_only": 0,
    "rmw_implementation": "rmw_cyclonedds_cpp",
    "network_interface": "enp3s0",
    "robot_id": "dsr01",
    "robot_model": "m0609",
    "robot_host": "192.168.1.100",
    "robot_port": 12345,
    "robot_mode": "real",
    # 그리퍼는 로봇과 다른 IP(OnRobot Compute Box)를 쓴다 - task_executor의 RG("rg2", ...) 기본값과 동일
    "gripper_model": "rg2",
    "gripper_host": "192.168.1.1",
    "gripper_port": 502,
    "jog_server_url": "http://127.0.0.1:8020",
    "default_time_scale": 3.0,
    "wakeword": "hello_rokey",
    # --- 모션 튜닝 (ditto_system/tuning.py가 DITTO_* env로 읽는다) ---
    # 기본값은 ditto_system 쪽 상수와 반드시 같아야 한다. 여기 값은 항상
    # export되므로, 다르면 UI를 거친 실행만 조용히 다르게 움직이게 된다.
    "vel_mm_s": 180.0,
    "acc_mm_s2": 60.0,
    "joint_vel_deg_s": 30.0,
    "joint_acc_deg_s2": 30.0,
    "z_grasp_offset_mm": -30.0,
    "normalize_tool_orientation": 1,
    "grasp_pinch_threshold_m": 0.08,
    "release_pinch_threshold_m": 0.13,
}

# 설정 키 -> ditto_system이 읽는 환경변수 이름 (tuning.py의 DITTO_ 접두사 포함).
# 여기 있는 키만 build_setup_cmd()가 export한다.
_TUNING_ENV_KEYS = {
    "vel_mm_s": "DITTO_VEL_MM_S",
    "acc_mm_s2": "DITTO_ACC_MM_S2",
    "joint_vel_deg_s": "DITTO_JOINT_VEL_DEG_S",
    "joint_acc_deg_s2": "DITTO_JOINT_ACC_DEG_S2",
    "z_grasp_offset_mm": "DITTO_Z_GRASP_OFFSET_MM",
    "normalize_tool_orientation": "DITTO_NORMALIZE_TOOL_ORIENTATION",
    "grasp_pinch_threshold_m": "DITTO_GRASP_PINCH_THRESHOLD_M",
    "release_pinch_threshold_m": "DITTO_RELEASE_PINCH_THRESHOLD_M",
}

_ENV_OVERRIDE_KEYS = {
    "ros_domain_id": "ROS_DOMAIN_ID",
    "ros_localhost_only": "ROS_LOCALHOST_ONLY",
    "rmw_implementation": "RMW_IMPLEMENTATION",
    "network_interface": "DITTO_NET_IFACE",
    "robot_id": "DOOSAN_ROBOT_ID",
    "robot_model": "DOOSAN_ROBOT_MODEL",
    "robot_host": "DOOSAN_ROBOT_HOST",
}


# 튜닝값 허용 범위 (min, max). 여기 값이 그대로 로봇 속도가 되므로, 오타 한 번이
# 위험한 동작으로 이어진다 — 설정 저장 시점에 막는다. 범위는 실기에서 쓰던 값
# (속도 30~60mm/s)의 위아래로 여유를 준 것이다.
_TUNING_RANGES = {
    "vel_mm_s": (1.0, 250.0),
    "acc_mm_s2": (1.0, 250.0),
    "joint_vel_deg_s": (1.0, 90.0),
    "joint_acc_deg_s2": (1.0, 90.0),
    "z_grasp_offset_mm": (-100.0, 50.0),
    "normalize_tool_orientation": (0, 1),
    "grasp_pinch_threshold_m": (0.01, 0.30),
    "release_pinch_threshold_m": (0.01, 0.40),
}


class ConfigInvalid(ValueError):
    """설정값이 형식/범위에 안 맞음. 라우터가 400으로 변환한다."""


def _coerce(key: str, value: Any) -> Any:
    """DEFAULTS의 타입에 맞춰 변환하고, 튜닝값이면 범위까지 확인한다."""
    default = DEFAULTS[key]
    if isinstance(default, bool):
        return bool(value)
    if isinstance(default, (int, float)):
        try:
            value = type(default)(value)
        except (TypeError, ValueError):
            raise ConfigInvalid(f"'{key}'는 숫자여야 합니다 (받은 값: {value!r}).")
    if key in _TUNING_RANGES:
        lo, hi = _TUNING_RANGES[key]
        if not lo <= value <= hi:
            raise ConfigInvalid(f"'{key}'는 {lo}~{hi} 범위여야 합니다 (받은 값: {value}).")
    return value


def load_config() -> Dict[str, Any]:
    cfg = dict(DEFAULTS)
    for key, env_key in _ENV_OVERRIDE_KEYS.items():
        val = os.environ.get(env_key)
        if val not in (None, ""):
            cfg[key] = type(DEFAULTS[key])(val) if isinstance(DEFAULTS[key], int) else val
    if os.path.isfile(UI_CONFIG_JSON):
        try:
            with open(UI_CONFIG_JSON, encoding="utf-8") as f:
                saved = json.load(f)
            cfg.update({k: v for k, v in saved.items() if k in DEFAULTS})
        except (OSError, json.JSONDecodeError, AttributeError):
            pass
    return cfg


def save_config(patch: Dict[str, Any]) -> Dict[str, Any]:
    current = {}
    if os.path.isfile(UI_CONFIG_JSON):
        try:
            with open(UI_CONFIG_JSON, encoding="utf-8") as f:
                current = json.load(f)
        except (OSError, json.JSONDecodeError):
            current = {}
    # 전부 검증한 뒤에 한 번에 반영한다 - 중간에 실패해서 일부만 저장되면
    # 화면에 보이는 값과 실제 파일이 어긋난다.
    clean = {k: _coerce(k, v) for k, v in patch.items() if k in DEFAULTS}
    current.update(clean)
    os.makedirs(os.path.dirname(UI_CONFIG_JSON), exist_ok=True)
    with open(UI_CONFIG_JSON, "w", encoding="utf-8") as f:
        json.dump(current, f, indent=2, ensure_ascii=False)
    return load_config()


def build_setup_cmd(cfg: Dict[str, Any] = None) -> str:
    """bash -lc 로 실행할 소싱/환경 프리앰블. 실행명령어.txt [0] 공통 준비와 동일."""
    cfg = cfg or load_config()
    cyclone_uri = (
        '<CycloneDDS xmlns="https://cdds.io/config"><Domain><General><Interfaces>'
        f'<NetworkInterface name="{cfg["network_interface"]}"/>'
        "</Interfaces></General></Domain></CycloneDDS>"
    )
    parts = [
        f'source /opt/ros/{cfg["ros_distro"]}/setup.bash',
        f'if [ -f {shlex.quote(cfg["cobot_ws"])}/install/setup.bash ]; then '
        f'source {shlex.quote(cfg["cobot_ws"])}/install/setup.bash; fi',
        f'if [ -f {shlex.quote(WS_ROOT)}/install/setup.bash ]; then '
        f'source {shlex.quote(WS_ROOT)}/install/setup.bash; fi',
        f'export ROS_DOMAIN_ID={int(cfg["ros_domain_id"])}',
        f'export ROS_LOCALHOST_ONLY={int(cfg["ros_localhost_only"])}',
        f'export RMW_IMPLEMENTATION={shlex.quote(cfg["rmw_implementation"])}',
        f'export CYCLONEDDS_URI={shlex.quote(cyclone_uri)}',
        f'export DITTO_WS={shlex.quote(WS_ROOT)}',
    ]
    # 모션 튜닝값. 노드는 ditto_system/tuning.py로 읽고, 값이 없으면 소스
    # 기본값으로 돌아가므로 여기서 빠져도 동작 자체는 깨지지 않는다.
    for key, env_key in _TUNING_ENV_KEYS.items():
        parts.append(f"export {env_key}={shlex.quote(str(cfg[key]))}")
    return " && ".join(parts)


def summary() -> Dict[str, Any]:
    """설정 화면 / 시스템 진단용 요약."""
    cfg = load_config()
    return {
        "config": cfg,
        "defaults": DEFAULTS,
        "workspace": WS_ROOT,
        "config_file": UI_CONFIG_JSON,
        "config_file_exists": os.path.isfile(UI_CONFIG_JSON),
        "install_setup_exists": os.path.isfile(os.path.join(WS_ROOT, "install", "setup.bash")),
        "cobot_ws_exists": os.path.isfile(
            os.path.join(cfg["cobot_ws"], "install", "setup.bash")
        ),
        "setup_cmd": build_setup_cmd(cfg),
    }
