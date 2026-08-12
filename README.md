# Ditto — 사람 시연으로 로봇 스킬을 만들고 음성으로 실행하는 시스템

**운칠기삼 · 협동로봇 프로젝트 2**

사람이 도구를 쥐고 한 번 시연하면, 그 궤적을 로봇이 재현 가능한 **스킬(skill)** 로
변환하고, 이후에는 **자연어 음성 명령**으로 그 스킬을 불러 실행합니다.

```
사람 시연 ──> 스무딩 ──> 세그멘테이션 ──> Canonical Skill
   (손 추적)              (primitive fitting)        │
                                                     ▼
"망치질 해줘" ──> STT ──> 의도 분류 ──> 스킬 조회 ──> 로봇 실행
```

---

## 1. 무엇이 들어 있나

| 패키지 | 역할 |
|---|---|
| `src/ditto_system` | 핵심. 시연 녹화 · 궤적 처리 · 스킬 생성 · 로봇 실행 |
| `src/ditto_ui` | 펜던트 웹 UI (FastAPI + 순수 JS). 파이프라인 전체를 화면에서 조작 |
| `src/voice_processing` | 웨이크워드("Hello Rokey") · STT · 의도 추출 |

### 주요 기술 요소

- **손·도구 3D 추적** — MediaPipe 손 랜드마크 + RealSense depth로 파지 지점과
  도구 자세를 베이스 좌표계에서 추정
- **Open-vocabulary 도구 검출** — GroundingDINO(박스) + MobileSAM(마스크).
  프롬프트만 바꾸면 새 도구를 학습 없이 인식
- **궤적 → 프리미티브 변환** — 시연 궤적을 `movel` / `movec` / `spline` 구간으로
  분해하고, 재현 오차(fidelity)가 기준을 넘으면 스킬 저장을 거부
- **도구 자세 정규화** — 스킬 궤적은 시연 당시 도구 방향 기준이라, 도구가 다른
  방향으로 놓여 있으면 잡아 올린 뒤 손목을 돌려 시연 방향으로 되돌린 후 실행
- **도구 머리(head) 앞/뒤 판정** — PCA 주축은 180° 주기라 망치 머리가 어느 쪽인지
  모릅니다. DINO의 부분 프롬프트 박스 + 양 끝 실제 높이차 두 가지 관측으로 확정

---

## 2. 실행 환경

| 항목 | 버전 |
|---|---|
| OS | Ubuntu 22.04 |
| ROS2 | Humble |
| Python | 3.10 |
| 로봇 | 두산로보틱스 M0609 (`doosan-robot2` / DSR_ROBOT2) |
| 그리퍼 | OnRobot RG2 (Modbus TCP, Compute Box) |
| 카메라 | Intel RealSense D435i |

---

## 3. 설치

### 3-1. 사전 준비

ROS2 Humble과 두산 `doosan-robot2`(`~/cobot_ws`)가 먼저 설치되어 있어야 합니다.

```bash
source /opt/ros/humble/setup.bash
source ~/cobot_ws/install/setup.bash
```

### 3-2. Python 의존성

```bash
pip install -r requirements.txt
```

> `torch`는 CUDA 빌드입니다. GPU 환경에 맞는 인덱스를 쓰세요:
> `pip install torch==2.6.0 --index-url https://download.pytorch.org/whl/cu124`

### 3-3. API 키 설정 (필수)

음성 의도 분류와 스킬 코드 생성에 OpenAI API를 씁니다.

```bash
cp src/ditto_system/resource/.env.example src/ditto_system/resource/.env
cp src/voice_processing/resource/.env.example src/voice_processing/resource/.env
# 두 파일을 열어 OPENAI_API_KEY 값을 채웁니다
```

> ⚠️ `.env`는 `.gitignore`에 등록되어 있습니다. 커밋하면 colcon 빌드 로그
> (`log/build_*/events.log`)에 환경변수 덤프로도 함께 남아 지우기 까다롭습니다.

### 3-4. 빌드

```bash
colcon build
source install/setup.bash
```

---

## 4. 사용법

전체 명령어는 [`실행명령어.txt`](실행명령어.txt)에 순서대로 정리되어 있습니다.
아래는 요약입니다.

### 파이프라인 A — 사람 시연을 스킬로 만들기

```bash
# 로봇 브링업 (별도 터미널)
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py \
    mode:=real host:=192.168.1.100 port:=12345 model:=m0609

ros2 run ditto_system record_trajectory      # 1) 시연 녹화 (+ 자동 스무딩)
ros2 run ditto_system verify_trajectory <smoothed.json>   # 2) 좌표 안전 확인
ros2 run ditto_system dense_replay <smoothed.json> --dry-run --time-scale 3.0
                                             # 3) ★ 재현 검증 (스킬화 전 필수)
ros2 run ditto_system segment_trajectory <smoothed.json>  # 4) 스킬 생성
ros2 run ditto_system skill_registry         # 5) 등록 확인
```

녹화는 도구를 카메라에 보여주고 **엄지+검지로 잡으면 시작**, 손을 펴면 종료됩니다.

### 파이프라인 B — 음성으로 실행

```bash
ros2 run ditto_system get_keyword     # 웨이크워드 대기 (별도 터미널)
ros2 run ditto_system task_executor   # 메인 실행기
```

"Hello Rokey" → `"망치 가져와"` / `"망치질 해줘"` / `"솔질 해줘"` / `"볼트 조여줘"`

음성 없이 단일 실행:

```bash
ros2 run ditto_system task_executor --task hammering --tool hammer
```

### 파이프라인 C — 펜던트 UI

```bash
ros2 run ditto_ui ui_server     # http://127.0.0.1:8010/
```

화면 7개: Home / Workcell / Task Builder / Task Writer / 상태 / 조그 / 설정.
A~B 파이프라인 전체를 터미널 없이 조작할 수 있습니다.

> 조그·실행 엔드포인트에 인증이 없습니다. `--host 0.0.0.0`으로 외부에 열 때는
> 신뢰된 망에서만 사용하세요.

---

## 5. 모션 튜닝 (UI에서 실시간 조정)

속도·파지 깊이·pinch 임계 같은 값은 도구나 테이블 높이가 바뀔 때마다 다시
맞춰야 합니다. 예전에는 소스 상수를 고치고 재빌드해야 했지만, 지금은
**설정 → 모션 튜닝**에서 바꿀 수 있습니다.

```
설정 화면 → .runtime/ui_config.json → DITTO_* 환경변수로 export
         → ditto_system/tuning.py 가 읽음 (값이 없으면 소스 기본값)
```

조정 가능: 직선/관절 속도·가속도, 파지 Z 오프셋, 쥠·놓음 pinch 임계,
도구 자세 정규화 on/off. 저장 시 범위를 검증하며, **다음에 띄우는 노드부터**
적용됩니다(실행 중인 프로세스에는 반영되지 않음).

| 값 | 기본 | 비고 |
|---|---|---|
| `vel_mm_s` | 180 | movec 구간은 코드에서 ×2 → **360 mm/s** |
| `acc_mm_s2` | 60 | 짧은 구간에서는 이 값이 실제 속도를 제한 |
| `grasp_pinch_threshold_m` | 0.08 | 손잡이가 굵으면 키울 것 |

---

## 6. 디렉터리 구조

```
운칠기삼_협동2/
├── README.md
├── requirements.txt
├── 실행명령어.txt          전체 명령어 (순서대로)
├── docs/
│   ├── UI_ARCHITECTURE.md
│   └── UI_TESTING.md
└── src/
    ├── ditto_system/
    │   ├── ditto_system/   노드 13개 + 라이브러리 모듈
    │   ├── resource/       mobile_sam.pt · 핸드아이 캘리브레이션 · .env.example
    │   └── skills/         raw → smooth → canonical (시연 데이터 + 생성된 스킬)
    ├── ditto_ui/
    │   ├── ditto_ui/       FastAPI 서버 + 라우터 8개
    │   └── web/            프런트엔드 (빌드 없는 순수 ES 모듈)
    └── voice_processing/
```

### 스킬 데이터 스테이지

| 디렉터리 | 내용 |
|---|---|
| `raw/` | 시연 원본 (손 추적 결과) |
| `smooth/` | 스무딩본 + 비교 플롯 |
| `verify/`, `classify/`, `generate/` | 중간 검증 산출물 |
| `canonical/` | **최종 스킬** — `task_executor`가 실제로 부르는 것 |

현재 canonical 스킬 14개가 등록되어 있으며 **전부 fidelity PASS** 상태입니다.
(bring / hammering / brushing / tightening)

---

## 7. 참고 사항

- `task_executor_v2.py` + `hand_follow_v2.py`는 손 추종 방식을 `servol` 스트리밍으로
  바꿔 본 **실험 버전**입니다. 본선 경로는 `task_executor.py`이며, 두 파일 상단에
  분리한 이유가 적혀 있습니다.
- `hand_pointing.py`는 포인팅 포즈 판별을 시도했다가 실전 인식률 문제로
  **의도적으로 미사용** 상태입니다(파일 상단 주석 참고). 대신 검지 끝 연속 추적 +
  2초 정지 판정을 씁니다.
- `loosening`(반시계 풀기) task는 코드 경로가 준비되어 있으나 canonical 스킬이
  아직 녹화되지 않았습니다.
