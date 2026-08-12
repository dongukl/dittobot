"""
tuning.py

실기에서 자주 손보는 상수들을 환경변수로 덮어쓸 수 있게 한다.

왜 필요한가:
속도/그립 깊이/pinch 임계 같은 값은 도구를 바꾸거나 테이블 높이가 달라질
때마다 다시 맞춰야 한다. 지금까지는 소스 상수를 고치고 colcon build를 다시
돌려야 했는데, 이러면 시연 도중에는 사실상 손댈 수 없었다.

env 우선순위를 택한 이유: 노드들은 ditto_ui가 `ros2 run`으로 띄우는
별도 프로세스라(process_manager 참고), 설정을 넘기는 가장 얇은 통로가
셸 환경변수다. ditto_ui의 ros_env.build_setup_cmd()가 설정 화면에 저장된
값을 여기 이름 그대로 export하고, 노드는 아래 헬퍼로 읽는다.

값이 없거나 형식이 틀리면 조용히 기본값으로 돌아간다 - 튜닝값 오타 하나로
로봇 노드가 아예 안 뜨는 쪽이 훨씬 나쁘다.
"""

import os

_PREFIX = "DITTO_"


def _raw(name: str):
    val = os.environ.get(_PREFIX + name)
    return val.strip() if val and val.strip() else None


def tunable_float(name: str, default: float) -> float:
    val = _raw(name)
    if val is None:
        return default
    try:
        return float(val)
    except ValueError:
        print(f"[tuning] {_PREFIX}{name}={val!r} 을 숫자로 못 읽어 기본값 {default} 사용")
        return default


def tunable_bool(name: str, default: bool) -> bool:
    val = _raw(name)
    if val is None:
        return default
    return val.lower() in ("1", "true", "yes", "on")


def describe(names) -> dict:
    """지금 적용 중인 값 (진단/로그용). names: {상수이름: 실제값}"""
    return {
        n: {"value": v, "env": _PREFIX + n, "overridden": _raw(n) is not None}
        for n, v in names.items()
    }
