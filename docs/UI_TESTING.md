# Ditto Pendant UI — 통합 테스트 절차

하드웨어 의존도가 낮은 것부터 4단계로 올라간다. **아래 단계가 실패하면 위 단계는 보지 않는다**
(카메라·로봇 문제인지 UI 배선 문제인지 구분이 안 되기 때문).

전제: `colcon build --packages-select ditto_system ditto_ui && source install/setup.bash`

---

## L0 — 하드웨어 0개 (UI ↔ ditto_system 배선 검증)

가장 중요한 단계. 여기가 통과하면 **UI가 ditto_system을 제대로 부르고 있다**는 뜻이다:
경로 해석 · ROS 환경 소싱 · subprocess 실행 · stdout 파싱 · 산출물 표시가 전부 걸린다.

```bash
ros2 run ditto_ui ui_server     # 터미널 1
```

| # | 조작 | 통과 기준 |
|---|---|---|
| 0-1 | `curl -s localhost:8010/api/health` | `{"ok":true, "workspace":"/home/rokey/Desktop/ditto_ws", ...}` |
| 0-2 | 브라우저에서 http://127.0.0.1:8010/ | 7개 레일 + Home 히어로에 **실제 스킬명**이 뜸 (`hammering_v1`, segments 8) |
| 0-3 | 설정 → 진단 → "진단 실행" | 워크스페이스 / install / cobot_ws / ros2 / canonical 이 모두 OK |
| 0-4 | Task Writer ② 스무딩, 입력 `raw/hammering_v1.json` → 실행 | `PASS` + 산출물 2개(`smooth/*_smoothed.json`, `*_compare.png`) + `reversal 5 → 5` |
| 0-5 | Task Writer ③ 검증 → 실행 | `PASS` + `verify/*_verify.png`, "보기" 버튼으로 이미지가 열림 |
| 0-6 | Task Writer ⑤ 스킬화 → 실행 | `FIDELITY PASS` + 세그먼트 표 8행 + RMSE/max/ratio 숫자 표시 |
| 0-7 | Task Builder에서 스킬 추가 → 저장 | `.runtime/tasks/<name>.json` 파일 생성 |
| 0-8 | Home 새로고침 | 작업현황 차트에 막대가 생김 (`.runtime/run_log.jsonl`) |

CLI로 한 번에 확인하려면:

```bash
curl -s -X POST localhost:8010/api/pipeline/smooth \
  -H 'Content-Type: application/json' -d '{"input_path":"raw/hammering_v1.json"}' \
  | python3 -c "import json,sys; r=json.load(sys.stdin); print(r['verdict'], r['outputs'])"
```

> **검증됨 (2026-08-11)**: smooth PASS 5.14초 · verify PASS · segment `fidelity rmse 3.067mm
> max 7.729mm reversal 5→5 PASS` → `canonical/hammering_v1_skill.json` 생성.
> 카메라·로봇 없이 여기까지 전부 통과함.

---

## L1 — 카메라만 (로봇 없음)

```
Task Writer → ① 녹화 → 파일명/Task/Tool/Target 입력 → "--no-robot" 체크 → 녹화 시작
```

| 통과 기준 | 확인 위치 |
|---|---|
| 로그 첫 줄에 `[메타데이터] name=... task=... tool=... target=...` | 상태 화면 로그 tail |
| `[모드] --no-robot: 카메라 좌표계만 기록합니다` | 〃 |
| 좌표 오버레이 프레임이 화면에 뜸 | Writer ① 하단 프레임 박스 |
| 손 펴면 종료 → `skills/raw/<이름>.json` 생성 | Writer 우측 산출물 |

첫 두 줄은 **UI가 stdin으로 넣은 값이 노드에 그대로 도착했다**는 증거다. 여기까지 나오면
UI 배선은 정상이고, 그 뒤 실패는 카메라/모델 쪽 문제다.

> **현재 이 머신에서 막히는 지점** (2026-08-11 실측):
> ```
> ModuleNotFoundError: No module named 'mediapipe'   ← hand_pinch.py
> ```
> `pip install mediapipe` 필요. 그리고 RealSense가 USB에 없다 (`lsusb`에 Silicon Motion
> 웹캠만 있음). 카메라 대체 논의는 아래 "부록" 참고.

---

## L2 — 로봇만 (카메라 안 씀)

터미널 1에서 브링업을 먼저 띄운다:

```bash
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py \
  name:=dsr01 mode:=real host:=192.168.1.100 port:=12345 model:=m0609
```

| # | 조작 | 통과 기준 |
|---|---|---|
| 2-1 | 조그 화면 → "서버 시작" | 상단바 칩이 `실행 중 / jog_server`로 바뀜 |
| 2-2 | 몇 초 후 | joint_1~6에 **실제 각도**가 뜸 (`—`가 아니면 `/dsr01/joint_states` 연결 성공) |
| 2-3 | 안전 3체크 → "조그 활성화" | 축 ± 버튼이 열림 |
| 2-4 | 스텝 1° → joint_1 `＋` | 로봇이 1° 움직이고 표시값이 갱신됨 |
| 2-5 | 리밋 근처에서 `＋` 반복 | 리밋 초과 시 토스트로 거부 (로봇에 명령이 안 감) |
| 2-6 | 조그 켠 채 Task Writer ① 녹화 시작 | **409** — "로봇 슬롯을 '수동 조그'가 점유 중" (단일 슬롯 규칙 검증) |
| 2-7 | 상단 STOP | jog_server 종료, 조인트가 `—`로 |
| 2-8 | Writer ④ → dry-run 실행 | `PASS` + waypoint/속도 리포트, **로봇은 안 움직임** |

---

## L3 — 전체 (카메라 + 로봇)

| # | 조작 | 통과 기준 |
|---|---|---|
| 3-1 | Writer ④ dry-run PASS 후 "실물 실행" | 확인 모달 → 홈 → 도구 파지 → 궤적 → 반납 → 홈 |
| 3-2 | Home → 스킬 선택 → ▶ 실행 | 상태 화면 phase가 `TOOL_SEARCH → GRASP_WAIT → HAND_*  → DONE`으로 전이 |
| 3-3 | 상태 화면 | frame.jpg가 0.5초마다 갱신 |
| 3-4 | 음성: 상태 화면 → "시작" 후 "Hello Rokey" | voice 상태가 `listening → recording → processing → done`, transcript/intent 표시 |
| 3-5 | 실행 중 STOP | 프로세스 종료 + Home 차트에 `canceled`로 기록 |

---

## 부록 — 카메라를 웹캠으로 대체할 수 있나

**드롭인 대체는 불가능하다.** 이 파이프라인은 RGB가 아니라 **depth 기반**이다:

| 사용처 | depth로 하는 일 |
|---|---|
| `tool_detector.py` | 마스크 → depth → 카메라 XYZ(mm) 도구 위치 |
| `keypoint_tracker.py` | 추적 포인트 → depth → 궤적 3D 좌표 |
| `hand_pinch.py` | 엄지-검지 거리를 **미터로** 환산 → 파지 시작/종료 트리거 |
| `record_trajectory.py` | 저장되는 궤적 자체가 mm 단위 3D |

즉 웹캠을 꽂으면 "화면은 나오는데 궤적이 안 만들어지는" 상태가 된다.

선택지:

| 안 | 내용 | 코드 변경 | 쓸 수 있는 범위 |
|---|---|---|---|
| **A. RealSense 연결** | 원래 설계대로 | 0줄 | 전부 |
| **B. 카메라 어댑터 + 가짜 depth** | `camera.py`(RealSense / Webcam 공통 인터페이스) 추가, depth는 "카메라에서 Z₀ mm 고정 평면"으로 채움 | `ditto_system` 4개 파일의 `rs.pipeline` 블록 교체 + 신규 모듈 | UI·파이프라인 배선, 손 제스처 트리거, 궤적 **모양** 확인용. 스케일이 틀려서 **실물 로봇 실행에는 못 씀** |
| **C. 합성/기존 데이터로 우회** | `skills/raw/`에 이미 9개 있음 (`hammering_synth_01`, `brushing_synth_01` 등) | 0줄 | L0 전체 (②③④⑤) |

권장: **지금은 C로 UI를 검증**하고(이미 통과), 실제 시연 녹화는 **A**. B는 RealSense를 못
구하는 기간에 데모/개발을 이어가야 할 때만 값어치가 있다.
