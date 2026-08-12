# Ditto Pendant UI — 아키텍처 설계서

> **구현 상태 (2026-08-11)**: 이 설계대로 `src/ditto_ui` 패키지로 구현 완료.
> 실행법과 구현 세부는 [src/ditto_ui/README.md](../src/ditto_ui/README.md) 참고.
> 구현하면서 설계에서 바뀐 점은 "9. 구현 중 확정된 변경"에 정리했다.

두산로보틱스 M0609 티칭펜던트(Dart-Platform)의 정보구조(IA)를 차용해서
`ditto_ws`의 `ditto_system` 파이프라인을 조작하는 터치 UI를 만든다.

- 대상 화면: 1280×800 터치(펜던트 태블릿) / 데스크톱 브라우저 겸용
- 대상 로봇: Doosan M0609 (`dsr01`, real mode), OnRobot RG2, RealSense
- 기존 UI(`~/Desktop/ditto_UI/Dittobot`)는 **참조 자산**이고, 이 워크스페이스에
  `ditto_ui` 패키지로 새로 만든다 (경로 하드코딩·모놀리식 app.js를 승계하지 않기 위해).

---

## 1. 설계 원칙 (왜 이렇게 하는가)

| 원칙 | 내용 | 근거 |
|---|---|---|
| ditto_system은 수정 최소화 | UI는 기존 노드를 **실행/관찰**만 한다. 로직을 UI로 옮기지 않는다 | 노드들이 모듈 최상단에서 `rclpy.init()` + 카메라/그리퍼를 직접 잡음 |
| 백엔드는 rclpy를 import 하지 않는다 | 제어는 `subprocess`로 `ros2 run ditto_system <exe>`, 상태는 `.runtime/*` 파일 읽기 | rclpy 중복 init / spin 재진입 문제 (jog_server.py 주석에 실측 기록됨) |
| 로봇 점유는 단일 슬롯 | record / dense_replay / task_executor / jog_server 중 **동시에 하나만** | 같은 물리 로봇 + 카메라 + 그리퍼를 공유 |
| 빌드 스텝 없음 | 프론트는 순수 ES 모듈 + CSS. npm/webpack 없음 | 로봇 PC에 node 툴체인 의존성 만들지 않기, colcon 재빌드 없이 UI 수정 |
| 위험 동작은 명시적 게이트 | 조그 활성화 3-체크, replay는 dry-run 선행, 상단 상시 정지 버튼 | 실물 M0609가 즉시 움직임 |

---

## 2. 전체 구조

```
┌───────────────────────────────────────────────────────────────┐
│ Layer 4  Pendant Frontend  (static ES modules, no build)      │
│   web/  index.html + shell(레일/탑바) + screens/*.js          │
└───────────────┬───────────────────────────────────────────────┘
                │ REST /api/*  +  SSE /api/events  +  MJPEG-ish /api/status/frame.jpg
┌───────────────▼───────────────────────────────────────────────┐
│ Layer 3  ditto_ui backend  (FastAPI, :8010, rclpy 없음)       │
│   routers: status, workcell, skills, pipeline, task, jog,     │
│            voice, system                                      │
│   services: process_manager / runtime_bus / run_log / paths   │
└───────┬───────────────────────┬───────────────────────────────┘
        │ subprocess(bash -lc)  │ HTTP proxy :8020
┌───────▼───────────────┐ ┌─────▼─────────────────────────────┐
│ Layer 2  ditto_system │ │ jog_server (ros2 run, 기존)        │
│  record_trajectory    │ │  GET /status POST /enable /movej   │
│  smooth/verify/segment│ │       /stop                        │
│  dense_replay         │ └───────────────────────────────────┘
│  task_executor        │
│  get_keyword          │
└───────┬───────────────┘
        │ 파일 기반 상태 버스 (.runtime/) + skills/
┌───────▼───────────────────────────────────────────────────────┐
│ Layer 1  DSR_ROBOT2 / dsr_bringup2 / RealSense / OnRobot      │
└───────────────────────────────────────────────────────────────┘
```

### 상태 버스 (.runtime/) — 기존 그대로 사용

| 파일 | 생산자 | 내용 |
|---|---|---|
| `status.json` | `task_executor`, `robot_replay` | `{phase, status_text, updated_at}` — phase: `IDLE / TOOL_SEARCH / GRASP_WAIT / HAND_SEARCH / HAND_FOLLOW / DONE` |
| `voice_status.json` | `get_keyword` | `{state, transcript, intent}` — state: `listening_for_wakeword / recording / processing / done` |
| `frame.jpg` | `task_executor`, `robot_replay` | 최신 카메라 프레임 |
| `coords_frame.jpg` | `record_trajectory` | 녹화 중 좌표 오버레이 프레임 |
| `run_log.jsonl` | **ditto_ui 백엔드(신규)** | 실행 이력 1줄 = 1건 `{ts, kind, skill_id, result, duration}` → 홈 "작업현황" 차트 소스 |

> `run_log.jsonl`만 신규다. ditto_system 노드는 건드리지 않고, 백엔드가 프로세스
> 시작/종료를 관찰해서 직접 append 한다.

---

## 3. 패키지 배치

```
ditto_ws/
├── docs/UI_ARCHITECTURE.md          ← 이 문서
└── src/
    ├── ditto_system/                ← 기존 (수정 없음)
    └── ditto_ui/                    ← 신규 ament_python 패키지
        ├── package.xml
        ├── setup.py                 # entry_point: ui_server
        ├── ditto_ui/
        │   ├── paths.py             # 워크스페이스/스킬/런타임/WEB_DIR 경로 해석
        │   ├── server.py            # FastAPI 조립 + StaticFiles 마운트 + main()
        │   ├── process_manager.py   # 로봇/음성 슬롯, 신호 정리, stdin 주입, 동기 실행
        │   ├── runtime_bus.py       # .runtime/* 폴링 → 변경 시 SSE 브로드캐스트
        │   ├── run_log.py           # 실행 이력 append / 집계
        │   ├── ros_env.py           # source 스크립트/도메인/DDS 환경 (설정 화면에서 변경)
        │   └── routers/
        │       ├── status.py  workcell.py  skills.py  pipeline.py
        │       └── task.py    jog.py       system.py   # 음성 제어는 system.py에 포함
        └── web/                     ← 정적 프론트 (colcon 미설치, 소스 직접 서빙)
            ├── index.html
            ├── css/  tokens.css  shell.css  components.css
            └── js/
                ├── main.js         # 해시 라우터 + 셸(레일/상단바) 갱신
                ├── api.js          # fetch 래퍼 (에러 토스트 일원화) + 모달
                ├── bus.js          # SSE 구독 → 화면들이 공유하는 단일 상태
                ├── dom.js          # h() 헬퍼 + 포맷터
                └── screens/        # home.js workcell.js builder.js writer.js
                                    # status.js jog.js settings.js
```

**`web/`를 colcon으로 설치하지 않는 이유**: 프론트 한 줄 고칠 때마다
`colcon build`를 강요하지 않기 위해. `paths.py`가 `WS_ROOT/src/ditto_ui/web`을
직접 가리킨다 (`skills/`를 share에 넣지 않은 `ditto_system/setup.py`와 동일한 판단).

**실행**: `ros2 run ditto_ui ui_server` → `http://127.0.0.1:8010/`

---

## 4. 화면 설계 — 펜던트 IA 매핑

펜던트 좌측 레일: `Home / Workcell Manager / Task Builder / Task Writer / 상태 / 조그 / 설정`
→ 그대로 유지하되 각 화면의 내용을 ditto 도메인으로 채운다.

### 공통 셸
- **좌측 레일**: 7개 아이콘 + 라벨 (터치 타깃 ≥ 72px)
- **상단바**: 현재 Task명 / 로봇 연결·모드 칩(`수동 대기` 자리) + 타임스탬프 / 새로고침 /
  **🔴 STOP**(상시 노출, 현재 로봇 슬롯 프로세스에 SIGINT)
- **하단 토스트**: 백엔드 에러·경고 일원화

### 4.1 Home (대시보드)
| 펜던트 요소 | ditto 매핑 |
|---|---|
| 큰 파란 카드 `태스크 / 프로그램 라인 33 / ▶ 실행` | 선택된 skill 또는 Task 시퀀스. "프로그램 라인" = canonical skill의 **세그먼트 수**. ▶는 dry-run 여부 확인 후 `task_executor` 기동 |
| 타일 `로봇 0 워크스페이스` | 브링업/조인트 상태 (연결 O/X, 현재 자세) |
| 타일 `엔드이펙터 0 항목` | OnRobot RG2 (`onrobot.py`) 연결·개폐 상태 |
| 타일 `작업기계 0 항목` | 등록된 도구 카탈로그 (`tasks.py TOOL_PROMPTS`) 수 |
| 타일 `주변장치 0 항목` | RealSense / 마이크(get_keyword) 상태 |
| `작업현황` 라인차트 (목표/작업 횟수) | `run_log.jsonl` 일자별 실행 성공·실패 건수 |

### 4.2 Workcell Manager
펜던트의 4섹션(로봇 / 엔드이펙터 / 작업기계 / 주변장치) + 각 항목 `+` 추가 구조 유지.

- **로봇**: `General`(host/port/model/namespace/도메인) · `World Coordinates`
  (`T_gripper2camera.npy` 핸드아이 행렬 뷰어+재계산 링크) · `Robot Limits`
  (jog_server의 `JOINT_LIMITS_DEG`) · `Normal I/O`·`Safety I/O`(읽기전용) ·
  `Safety Stop Modes` · `System Variable`(홈 포즈, time-scale 기본값, `.env` 키 존재 여부) ·
  `Nudge`(조그 화면으로 이동)
- **엔드이펙터**: `RG2_v1` 등 프로파일 카드 (TCP, 개폐 폭, 시리얼 포트)
- **작업기계**: 도구 카탈로그 — hammer / brush / screwdriver / wrench + 검출 프롬프트 편집
- **주변장치**: RealSense(해상도/FPS), 마이크(웨이크워드 모델 `hello_rokey`)

### 4.3 Task Writer — "시연 → 스킬" 파이프라인 (핵심 화면)
`실행명령어.txt`의 PIPELINE A를 5스텝 위저드로 시각화. 각 스텝은 **완료 배지 + 로그 + 산출물 미리보기**.

```
① 녹화     record_trajectory        → skills/raw/*.json        (coords_frame.jpg 라이브)
② 스무딩   smooth_trajectory        → skills/smooth/*.json     (*_compare.png)
③ 검증     verify_trajectory        → skills/verify/*.png
④ 재현     dense_replay --dry-run   → 통과 시에만 실제 실행 버튼 활성화
⑤ 스킬화   segment_trajectory       → skills/canonical/*.json  (fidelity PASS 여부)
```
- ①은 대화형 창(ESC 종료)이라 start/stop 두 호출로 제어 (기존 방식 유지)
- ②③⑤는 동기 실행 후 stdout 파싱해서 PASS/FAIL 배지

### 4.4 Task Builder
canonical skill들을 **순서 시퀀스**로 조립 → `.runtime/tasks/<name>.json` 저장 → Home에서 실행.
- v1: 리스트 기반 (스킬 추가/순서변경/삭제, 각 스텝 파라미터 = tool, time-scale, target-mode)
- v2: 기존 프로젝트의 Blockly 자산 재사용 검토 (선택)

### 4.5 상태(Status)
`frame.jpg` 라이브 + phase 타임라인 + 음성 상태(`voice_status.json`: 웨이크워드/STT 텍스트/intent) +
현재 프로세스 로그 tail 40줄.

### 4.6 조그(Jog)
`jog_server`(:8020) 프록시. 안전 3-체크(`workspace_cleared`/`estop_ready`/`acknowledge_direct_motion`)를
통과해야 6축 ± 버튼 활성화. 스텝 각도 선택(1°/5°/10°), 리밋 초과는 버튼 비활성으로 사전 차단.

---

## 5. API 계약

```
GET  /api/health
GET  /api/events                 SSE: status/voice/process/joint 변경 push (5Hz 폴링 → 변경 시만 전송)

GET  /api/status                 .runtime/status.json
GET  /api/status/frame.jpg       최신 프레임 (?kind=coords 로 녹화 오버레이)
GET  /api/status/voice           .runtime/voice_status.json
GET  /api/status/process         현재 로봇 슬롯 {running, exe, args, started_at, log_tail}
POST /api/status/stop            로봇 슬롯 SIGINT (상단 STOP 버튼)

GET  /api/workcell               로봇/엔드이펙터/작업기계/주변장치 요약 (Home 타일 + WM 공용)
GET  /api/workcell/handeye       T_gripper2camera 4x4
GET  /api/workcell/limits        조인트 리밋

GET  /api/skills                 stage별(raw/smooth/verify/classify/generate/canonical) 파일 목록
GET  /api/skills/canonical       SkillRegistry.list_skills() (task/tool/target/segments)
GET  /api/skills/{stage}/{file}  JSON 또는 PNG 원본

POST /api/pipeline/record        {action: start|stop}
POST /api/pipeline/smooth        {input_path}
POST /api/pipeline/verify        {input_path}
POST /api/pipeline/segment       {input_path}
POST /api/pipeline/replay        {input_path, time_scale, dry_run, fixed_orientation}

GET  /api/task                   저장된 Task 시퀀스 목록
PUT  /api/task/{name}            Task 시퀀스 저장
POST /api/task/run               {task, tool} 또는 {name} → task_executor 기동
GET  /api/task/history           run_log.jsonl 집계 (Home 차트)

GET  /jog/status  POST /jog/enable  /jog/movej  /jog/stop     → :8020 프록시
POST /api/voice/start | /stop      get_keyword 상시 프로세스 제어
GET  /api/system/env               ROS 도메인/DDS/브링업 감지 결과
```

**동시성 규칙(백엔드 강제)**: `record | replay | task_run | jog` 는 같은 `robot` 슬롯.
점유 중 다른 요청은 `409` + 현재 점유자 정보를 반환하고, 프론트는 "○○ 실행 중 —
정지 후 진행" 모달을 띄운다.

---

## 6. 프론트 기술 선택

- **vanilla ES modules + CSS custom properties**, 프레임워크·번들러 없음
  - 화면 7개 · 위젯 수십 개 규모라 React 도입 이득 < 툴체인 비용
  - 기존 `dittobot-design/`의 자산(아이콘, Blockly vendor)을 그대로 가져올 수 있음
- **상태 관리**: `bus.js` 하나. SSE 이벤트 → `CustomEvent` 재발행 → 각 screen이 구독.
  화면은 `mount(el)/unmount()`만 구현하는 순수 모듈.
- **디자인 토큰**(`tokens.css`): 펜던트 팔레트 차용 — 헤더 블루 `#1a73c7`, 섹션
  그린 `#0f9d8f`, 딥블루 `#1746a2`, 배경 `#f4f6fb`. 터치 타깃 최소 56px,
  기본 폰트 18px, 숫자 타일 48px.
- **접근성/현장성**: 장갑 터치 고려한 간격, 색상만으로 상태 구분 금지(아이콘+텍스트 병기).

---

## 7. 기존 `ditto_UI/Dittobot`에서 가져올 것 / 버릴 것

| 자산 | 판단 |
|---|---|
| `backend/process_manager.py` | **이식** — 프로세스 그룹 SIGINT→TERM→KILL, 로그 링버퍼가 검증됨. 단 `DITTO_WS` 하드코딩을 `ditto_system.paths` 사용으로 교체 |
| `backend/routes/jog.py` | **이식** — :8020 프록시 응답 모양 유지 |
| `backend/routes/{status,skills,pipeline}.py` | **참고 후 재작성** — 경로 하드코딩(`~/Desktop/Dittobot/ditto_ws`) 제거, canonical stage 추가 |
| `frontend/app.js` (3,276줄) | **폐기** — 단일 파일 모놀리식. 화면별 모듈로 재작성 |
| `frontend/assets`, `vendor/blockly` | **재사용** |
| README의 ROS 환경 블록(도메인 78, cyclonedds `enp3s0`) | **`ros_env.py`로 이관**, 환경변수로 오버라이드 가능하게 |

---

## 8. 단계별 구현 계획

| 단계 | 산출물 | 검증 기준 |
|---|---|---|
| **P0** 골격 | `ditto_ui` 패키지 + FastAPI + 셸(레일/탑바) + `/api/health` `/api/status` `/api/skills` + Home 읽기전용 | `ros2 run ditto_ui ui_server` 후 브라우저에서 현재 phase·스킬 목록이 보임 (로봇 없이) |
| **P1** 관찰 | SSE `/api/events`, 상태 화면(프레임/음성/로그), 프로세스 슬롯 + STOP | task_executor를 수동 실행했을 때 UI가 phase 전이를 실시간 반영 |
| **P2** 조작 | 조그 화면(3-체크 게이트), Task 실행(단일 skill), run_log 기록 | 조그 6축 이동 + `--task hammering` 실행이 UI에서 완결 |
| **P3** 저작 | Task Writer 5스텝 파이프라인 | 녹화→스무딩→검증→dry-run→스킬화가 UI만으로 끝남 |
| **P4** 조립 | Task Builder 시퀀스, Workcell Manager 전 섹션, 작업현황 차트 | 펜던트 IA 전 화면 동작 |

각 단계는 **로봇 없이 검증 가능한 경로**(`--no-robot`, dry-run, 파일 기반 상태)를 먼저 확보하고
하드웨어 연동을 붙인다.

---

## 9. 구현 중 확정된 변경

설계 시점에 몰랐던 사실 때문에 바뀐 것들. 설계서 본문보다 이쪽이 실제 코드다.

| 항목 | 설계 | 구현 | 이유 |
|---|---|---|---|
| API 접두사 | `/jog/*`, `/api/voice/*` | `/api/jog/*`, `/api/system/voice/*` | 기존 프론트를 승계하지 않으므로 경로를 `/api/*`로 통일 |
| 조그 서버 | 사람이 따로 `ros2 run` | UI가 `POST /api/jog/server/start`로 직접 기동 | `jog_server`도 로봇을 점유하므로 같은 슬롯에서 관리해야 충돌을 막을 수 있다 |
| stdin | 고려 안 함 | 항상 `PIPE`, 필요한 값은 미리 주입 | `record_trajectory`는 4줄(파일명/Task/Tool/Target), `dense_replay` 실물 실행은 `yes`를 `input()`으로 묻는다. 서버 tty를 물려주면 프로세스가 영영 멈춘다 |
| 실물 재현 확인 | 터미널 `yes` | UI `confirm=true` + dry-run 선행 | `dense_replay`가 `sys.stdin.isatty()`로 확인을 건너뛰므로 터미널 게이트가 무력화된다 |
| 조인트 상태 | 백엔드가 직접 | `jog_server`(:8020) 프록시 | 백엔드가 rclpy를 안 쓰므로 `/dsr01/joint_states`를 읽을 통로가 jog_server뿐이다 |
| 워크셀 구성 | 하드코딩 | `jog_server.py` / `tasks.py`를 **ast로 파싱** | 그 모듈들은 rclpy/DSR_ROBOT2를 최상단에서 import해서 백엔드로 끌어올 수 없다. 리터럴만 `ast.literal_eval`로 뽑는다 |
| 시퀀스 실행 | 전체 스텝 실행 | **첫 스텝만** 실행 | `task_executor`가 이미 픽업→확인→핸드오버 상태기계를 갖고 있다. 그 위에 UI 러너를 얹으면 실행 주체가 둘이 된다 — 시퀀스 입력은 `task_executor` 쪽에 추가하는 것이 맞다 |
| 설정 | 코드/환경변수 | `.runtime/ui_config.json` + 설정 화면 | 도메인·인터페이스·로봇 주소를 장비마다 코드 수정 없이 바꾸기 위해 |

미구현으로 남긴 것: **RViz 3D 뷰**(자리만 확보), **인증**(원격 접속 시 필요),
**시퀀스 전체 실행**.

---

## 10. 미결 사항

| # | 항목 | 현재 처리 | 남은 결정 |
|---|---|---|---|
| 1 | ROS_DOMAIN_ID / DDS 인터페이스 | 기본값 `78` + `enp3s0`, 설정 화면에서 변경 가능 (`.runtime/ui_config.json`) | 이 장비의 실제 값 확인 후 한 번 저장하면 끝 |
| 2 | UI 구동 위치 | 기본 `127.0.0.1:8010` (로컬 전용) | 태블릿 원격 접속을 쓸 거면 `--host 0.0.0.0` + **토큰 게이트 추가 필요** (지금은 인증 없음) |
| 3 | Task Builder 범위 | 리스트 시퀀스로 구현 | Blockly 블록 편집이 필요한지 |
| 4 | RViz 뷰 | 플레이스홀더 | 3D를 실제로 띄우려면 web_video_server / rosbridge 등 별도 스트리밍 수단 결정 |
