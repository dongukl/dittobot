"""
그리퍼 - OnRobot RG2 직접 제어 (Modbus TCP).

로봇(DSR)과 달리 그리퍼는 별도 IP(Compute Box, 기본 192.168.1.1:502)라서
ros2/rclpy를 거치지 않고 여기서 바로 레지스터를 쓴다. 프로토콜 구현은
ditto_system/onrobot.py를 그대로 쓴다 - UI가 레지스터 번호를 따로 들고 있으면
장비가 바뀔 때 두 곳이 어긋난다.

import는 함수 안에서 한다. ditto_system이 빌드/소싱되지 않은 상태에서도
UI 자체는 떠야 하고(server.py 주석 참고), 그 경우엔 503으로 이유를 알려준다.

연결은 요청마다 열고 닫는다. task_executor도 같은 그리퍼에 붙기 때문에,
UI가 소켓을 계속 물고 있으면 실행 중인 작업 쪽 연결과 겹칠 수 있다.
"""

import time
from typing import Any, Dict, Optional

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel

from ..process_manager import manager
from ..ros_env import load_config

router = APIRouter()

# RG2 상태 레지스터(268) bit0 = busy. 명령 직후 폴링해서 모션이 끝난 뒤의
# 실제 폭을 돌려준다 (task_executor처럼 sleep으로 때우지 않는다).
STATUS_REGISTER = 268
UNIT_ID = 65
MOTION_TIMEOUT_SEC = 3.0
POLL_INTERVAL_SEC = 0.05


class WidthRequest(BaseModel):
    width_mm: float
    force_n: Optional[float] = None


def _require_slot_free() -> None:
    """실행 중인 작업이 그리퍼를 쥐고 있는 동안의 수동 개폐를 막는다.

    파지한 채 망치질하는 도중에 열면 도구가 그대로 떨어진다. STOP으로 작업을
    정리하면 슬롯이 비고, 그때는 (도구를 물고 있더라도) 열어서 회수할 수 있다.
    """
    if manager.robot.is_running():
        label = manager.robot.meta.get("label") or manager.robot.exe
        raise HTTPException(
            409,
            f"'{label}' 실행 중에는 그리퍼를 직접 여닫을 수 없습니다. "
            "STOP으로 정지한 뒤 다시 시도하세요.",
        )


def _connect():
    cfg = load_config()
    host, port = cfg["gripper_host"], int(cfg["gripper_port"])
    model = str(cfg["gripper_model"]).lower()
    try:
        from ditto_system.onrobot import RG
    except ImportError as e:
        raise HTTPException(
            503,
            "ditto_system.onrobot 을 불러올 수 없습니다. ditto_system 빌드/소싱과 "
            f"pymodbus 설치를 확인하세요. ({e})",
        )
    try:
        rg = RG(model, host, port)
    except Exception as e:
        raise HTTPException(503, f"그리퍼({host}:{port}) 연결 실패: {e}")
    if not getattr(rg, "gripper", None):
        raise HTTPException(400, f"지원하지 않는 그리퍼 모델입니다: {model} (rg2/rg6)")
    if not rg.client.is_socket_open():
        raise HTTPException(503, f"그리퍼({host}:{port})에 연결할 수 없습니다. Compute Box 전원/네트워크를 확인하세요.")
    return rg, cfg


def _is_busy(rg) -> bool:
    result = rg.client.read_holding_registers(address=STATUS_REGISTER, count=1, unit=UNIT_ID)
    if result is None or getattr(result, "isError", lambda: False)():
        raise HTTPException(503, "그리퍼 상태 레지스터를 읽지 못했습니다.")
    return bool(result.registers[0] & 0b1)


def _wait_idle(rg) -> bool:
    """모션이 끝날 때까지(busy=0) 기다린다. 반환값은 시간 안에 끝났는지 여부."""
    deadline = time.time() + MOTION_TIMEOUT_SEC
    # 명령 직후에는 busy가 아직 서지 않았을 수 있어 한 박자 두고 본다
    time.sleep(POLL_INTERVAL_SEC * 2)
    while time.time() < deadline:
        if not _is_busy(rg):
            return True
        time.sleep(POLL_INTERVAL_SEC)
    return False


def _read_state(rg) -> Dict[str, Any]:
    try:
        width = rg.get_width_with_offset()
    except Exception:
        width = None
    return {"width_mm": round(width, 1) if width is not None else None}


def _command(action: str, width_mm: Optional[float] = None,
             force_n: Optional[float] = None) -> Dict[str, Any]:
    _require_slot_free()
    rg, cfg = _connect()
    try:
        # onrobot.py는 1/10 단위(mm, N)를 쓴다
        force_val = int(round(force_n * 10)) if force_n is not None else rg.max_force
        force_val = max(0, min(force_val, rg.max_force))
        if action == "open":
            rg.open_gripper(force_val)
            target_mm = rg.max_width / 10.0
        elif action == "close":
            rg.close_gripper(force_val)
            target_mm = 0.0
        else:
            width_val = int(round((width_mm or 0.0) * 10))
            if not 0 <= width_val <= rg.max_width:
                raise HTTPException(400, f"폭은 0~{rg.max_width / 10.0:.0f} mm 범위여야 합니다.")
            rg.move_gripper(width_val, force_val)
            target_mm = width_val / 10.0

        settled = _wait_idle(rg)
        state = _read_state(rg)
        return {
            "ok": True,
            "action": action,
            "target_width_mm": target_mm,
            "force_n": force_val / 10.0,
            "settled": settled,
            "host": f'{cfg["gripper_host"]}:{cfg["gripper_port"]}',
            **state,
        }
    except HTTPException:
        raise
    except Exception as e:
        raise HTTPException(503, f"그리퍼 명령 실패: {e}")
    finally:
        try:
            rg.close_connection()
        except Exception:
            pass


@router.get("/status")
def status():
    """연결/폭 조회. 실패해도 200으로 이유를 담아 준다 (상단바가 매번 토스트를 띄우지 않도록)."""
    cfg = load_config()
    info: Dict[str, Any] = {
        "host": f'{cfg["gripper_host"]}:{cfg["gripper_port"]}',
        "model": cfg["gripper_model"],
        "connected": False,
        "width_mm": None,
        "busy": None,
        "occupied_by": manager.robot.meta.get("label") if manager.robot.is_running() else None,
    }
    try:
        rg, _ = _connect()
    except HTTPException as e:
        info["detail"] = e.detail
        return info
    try:
        info["connected"] = True
        info["busy"] = _is_busy(rg)
        info.update(_read_state(rg))
    except Exception as e:
        info["detail"] = str(e)
    finally:
        try:
            rg.close_connection()
        except Exception:
            pass
    return info


@router.post("/open")
def open_gripper():
    return _command("open")


@router.post("/close")
def close_gripper():
    return _command("close")


@router.post("/width")
def move_gripper(req: WidthRequest):
    return _command("width", width_mm=req.width_mm, force_n=req.force_n)
