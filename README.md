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

## 1. 담당 역할 — 비전 파이프라인 & LLM 스킬 생성

### 1-1. 비전: 모델 4개를 엮어 도구 3D 좌표 추적

손이 도구를 쥐는 순간의 시야 가림(occlusion) 때문에 "매 프레임 재검출" 방식은
쓸 수 없었습니다. 그래서 **검출은 파지 직전 1회만, 이후는 추적**하는 구조로
설계하고, 4개의 서로 다른 모델을 파이프라인 단계별로 배치했습니다.

| 단계 | 모델 | 역할 | 파일 |
|---|---|---|---|
| 1. 파지 판정 | **MediaPipe Hands** | 손 랜드마크(21점)에서 엄지-검지 3D 거리(pinch distance)를 계산해 "쥠/놓음" 판정 | `hand_pinch.py` |
| 2. 도구 검출(1회) | **GroundingDINO** | 텍스트 프롬프트("hammer" 등)만으로 bbox 검출 — open-vocabulary라 새 도구도 학습 없이 인식 | `tool_detector.py` |
| 3. 마스크 생성(1회) | **MobileSAM** | GroundingDINO bbox를 프롬프트로 도구 실루엣 마스크 생성 | `tool_detector.py` |
| 4. 좌표 추적(연속) | **CoTracker3 online** (`facebookresearch/co-tracker`) | 마스크/박스 내부에서 keypoint 24개를 샘플링해 추적 시작 후, 이후 프레임은 재검출 없이 keypoint 2D 위치·visibility만 갱신 | `keypoint_tracker.py` |
| 5. 3D화 | RealSense depth + 직접 구현 | keypoint 2D + depth → 카메라 좌표 XYZ, RANSAC+Kabsch(SVD)로 rigid transform 추정 → 도구 6DoF pose | `pose_estimation.py` |

**직접 설계·해결한 문제들**

- **CoTracker online API의 프레임 손실 문제** — 기존 방식대로 슬라이딩 윈도우
  마지막 프레임만 쓰면 30fps 카메라에서 유효 pose가 초당 2~3.75Hz로 떨어져,
  망치질의 "내려치는" 구간처럼 0.2초 안에 끝나는 동작이 아예 기록되지 않는
  문제를 발견했습니다. `update_groups_dense()`를 직접 구현해 트리거마다 새로
  확정된 프레임 전부(step 프레임분)를 frame_index와 함께 받아오도록 바꿔,
  유효 pose FPS를 카메라 FPS 수준까지 올렸습니다.
- **CoTrackerOnlinePredictor 초기화 순서 버그** — 첫 호출(`is_first_step=True`)에서
  바로 이어 일반 호출을 하면 내부 윈도우 크기와 청크 크기가 어긋나
  `expanded size` shape 오류가 나고 이후 모든 추적이 죽는 문제를 실기에서
  재현·확인하고, 공식 데모와 동일한 2단계 트리거 순서로 고정했습니다.
- **도구 앞/뒤 판정** — PCA 주축(마스크든 keypoint든)은 180도 주기라 망치
  머리가 어느 방향인지 알 수 없다는 한계를 파악하고, SAM 마스크의 두께
  비대칭(머리 쪽이 손잡이보다 두꺼움)과 무게중심 쏠림(extent_ratio) 두 가지
  독립적 단서로 교차 검증해 head 방향을 확정하는 로직을 `tool_detector.py`에
  작성했습니다.
- **Depth 노이즈 대응** — keypoint 하나의 depth를 그대로 쓰지 않고, 주변
  패치의 median + MAD(median absolute deviation) 기반 이상치 제거를 거쳐
  읽고, 그래도 튀는 프레임은 rigid transform fit RMSE로 걸러 invalid 처리하는
  2중 방어를 `pose_estimation.py`에 넣었습니다.

### 1-2. LLM 기반 스킬 코드 생성

`generate_skill_code.py`에서 1단계 세그멘테이션 결과(segments.json)를
GPT(gpt-4o, LangChain `ChatOpenAI`)에 보내 로봇 실행 코드를 생성하는 단계를
설계·구현했습니다.

- **좌표는 LLM이 만들지 않는다** — 프롬프트에는 좌표를 아예 넣지 않고, GPT가
  결정하는 건 `move_type`(movel/movec 중 어느 쪽이 더 맞는지)·속도/가속도·
  blend_radius·판단 근거뿐입니다. 실제 x, y, z, yaw는 전부 비전 파이프라인이
  실측한 값을 그대로 사용해, LLM이 좌표를 지어낼 여지를 구조적으로 차단했습니다.
- **출력 검증 + 안전한 폴백** — GPT 응답을 JSON 스키마로 검증하고, 파싱
  실패나 세그먼트 누락 시 해당 구간은 안전한 기본값(movel, 기본 vel/acc,
  blend 없음)으로 자동 대체하도록 만들어, LLM 출력을 맹신하지 않는 구조로
  설계했습니다.
- **생성 코드는 항상 사람 검토 후 병합** — GPT가 만든 move plan + 실측 좌표를
  합쳐 Python 함수 코드를 생성하지만, 자동 실행은 하지 않고
  `verify_trajectory.py` 류 검증을 거쳐 사람이 `robot_replay.py`에 수동
  병합하는 것을 전제로 설계했습니다.

---

## 2. 무엇이 들어 있나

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

## 3. 실행 환경

| 항목 | 버전 |
|---|---|
| OS | Ubuntu 22.04 |
| ROS2 | Humble |
| Python | 3.10 |
| 로봇 | 두산로보틱스 M0609 (`doosan-robot2` / DSR_ROBOT2) |
| 그리퍼 | OnRobot RG2 (Modbus TCP, Compute Box) |
| 카메라 | Intel RealSense D435i |

---

## 4. 설치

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

## 5. 사용법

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

## 6. 모션 튜닝 (UI에서 실시간 조정)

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

## 7. 디렉터리 구조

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

## 8. 참고 사항

- `task_executor_v2.py` + `hand_follow_v2.py`는 손 추종 방식을 `servol` 스트리밍으로
  바꿔 본 **실험 버전**입니다. 본선 경로는 `task_executor.py`이며, 두 파일 상단에
  분리한 이유가 적혀 있습니다.
- `hand_pointing.py`는 포인팅 포즈 판별을 시도했다가 실전 인식률 문제로
  **의도적으로 미사용** 상태입니다(파일 상단 주석 참고). 대신 검지 끝 연속 추적 +
  2초 정지 판정을 씁니다.
- `loosening`(반시계 풀기) task는 코드 경로가 준비되어 있으나 canonical 스킬이
  아직 녹화되지 않았습니다.
