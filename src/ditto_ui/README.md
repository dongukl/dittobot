# ditto_ui — Ditto Pendant UI

두산 M0609 티칭펜던트의 정보구조를 차용해 `ditto_system` 파이프라인을 조작하는 웹 UI.
설계 배경은 [docs/UI_ARCHITECTURE.md](../../docs/UI_ARCHITECTURE.md), 화면 목업은
`Ditto_Pendant_UI.pptx`.

## 실행

```bash
cd ~/Desktop/ditto_ws
colcon build --packages-select ditto_ui   # 최초 1회
source install/setup.bash
ros2 run ditto_ui ui_server               # http://127.0.0.1:8010/
```

`--host 0.0.0.0 --port 8010` 으로 외부 접속을 열 수 있다. **인증이 없으므로**
조그·실행 엔드포인트가 그대로 노출된다 — 신뢰된 망에서만 쓸 것.

`web/`(HTML/CSS/JS)은 colcon install 대상이 아니라 소스 트리에서 바로 서빙된다.
프론트를 고쳤으면 브라우저 새로고침만 하면 되고, 재빌드는 백엔드(`ditto_ui/*.py`)를
고쳤을 때만 필요하다.

## 구조

```
ditto_ui/
├── server.py           FastAPI 조립 + StaticFiles 마운트 + main()
├── paths.py            워크스페이스/스킬/런타임 경로 해석
├── ros_env.py          소싱·도메인·DDS 환경 (.runtime/ui_config.json로 오버라이드)
├── process_manager.py  robot/voice 슬롯, SIGINT→TERM→KILL, stdin 주입, 동기 실행
├── runtime_bus.py      .runtime/* + 프로세스 + jog 상태를 5Hz로 합쳐 SSE로 push
├── run_log.py          .runtime/run_log.jsonl (실행 이력, Home 차트 소스)
└── routers/            status · workcell · skills · pipeline · task · jog · system

web/
├── index.html          셸(로고/상단바/레일/뷰)
├── css/                tokens · shell · components
└── js/
    ├── main.js         해시 라우터 + 상단바
    ├── bus.js          SSE 구독 (화면들이 공유)
    ├── api.js          fetch 래퍼 + 토스트 + 모달
    ├── dom.js          h() 헬퍼 + 포맷터
    └── screens/        home · workcell · builder · writer · status · jog · settings
```

## 설계상 지켜야 할 것

1. **백엔드는 rclpy를 import 하지 않는다.** `ditto_system` 노드들은 모듈 최상단에서
   `rclpy.init()`과 카메라/그리퍼를 잡는다. 같은 프로세스로 끌어오면 rclpy 중복 초기화와
   spin 재진입(`generator already executing`)이 난다. 제어는 subprocess, 상태는
   `.runtime/*` 파일, 조인트는 `jog_server`(:8020) HTTP로만 얻는다.
2. **로봇 슬롯은 하나.** `record_trajectory` / `dense_replay` / `task_executor` /
   `jog_server`는 상호배타. 충돌 시 409 + 점유자를 응답한다.
3. **stdin은 항상 PIPE.** `record_trajectory`는 파일명/Task/Tool/Target 4줄,
   `dense_replay` 실물 실행은 `yes` 한 줄을 `input()`으로 묻는다. 서버 tty를 물려주면
   영영 멈춘다. `dense_replay`는 `sys.stdin.isatty()`로 확인을 건너뛰므로, 그 게이트를
   UI의 dry-run 선행 + `confirm=true`로 대체했다.
4. **경로는 `paths.resolve_skill_path()`를 통과시킨다.** 프론트가 보낸 문자열이 그대로
   subprocess 인자가 되므로 `skills/` 밖을 가리키면 거부한다.
5. **ditto_system은 수정하지 않는다.** UI가 새로 쓰는 파일은 `.runtime/run_log.jsonl`,
   `.runtime/tasks/*.json`, `.runtime/ui_config.json` 세 가지뿐이다.

## 주요 API

| 경로 | 설명 |
|---|---|
| `GET /api/events` | SSE. status·voice·process·jog·frame 스냅샷을 변화 시에만 push |
| `GET /api/status`, `/frame.jpg?kind=frame\|coords`, `POST /stop` | 상태·프레임·정지 |
| `GET /api/skills`, `/canonical`, `/{stage}/{file}` | 스테이지별 파일, canonical 레지스트리 |
| `POST /api/pipeline/{record,smooth,verify,segment,classify,replay}` | PIPELINE A |
| `GET/PUT/DELETE /api/task/{name}`, `POST /api/task/run`, `/voice-loop` | 시퀀스·실행 |
| `GET /api/task/history/summary?days=7` | Home 작업현황 |
| `GET /api/jog/status`, `POST /server/start\|stop`, `/enable`, `/movej`, `/stop` | 조그 |
| `GET/PUT /api/system/config`, `/paths`, `/diagnostics`, `POST /voice/start\|stop` | 설정 |

## 아직 안 한 것

- **RViz 뷰**: 자리(플레이스홀더)만 있다. 실제 3D는 별도 스트리밍 수단이 필요하다.
- **시퀀스 전체 실행**: `task_executor`가 자체 상태기계(픽업→확인→핸드오버)를 갖고 있어,
  현재는 시퀀스의 **첫 스텝**만 `--task/--tool`로 넘긴다. 전체 실행은 `task_executor`에
  시퀀스 입력을 추가한 뒤 연결하는 것이 맞다.
- **인증**: 없음. 원격 접속을 열려면 토큰 게이트가 필요하다.
