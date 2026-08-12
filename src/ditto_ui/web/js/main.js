// 부팅 + 해시 라우터 + 셸(레일/상단바) 갱신.
// 화면 모듈은 { title, mount(el), unmount() } 만 구현한다.

import { api, modal, toast } from './api.js';
import { connect, refresh, state, subscribe } from './bus.js';
import { clear, fmt, h } from './dom.js';

import home from './screens/home.js';
import workcell from './screens/workcell.js';
import builder from './screens/builder.js';
import writer from './screens/writer.js';
import statusScreen from './screens/status.js';
import jog from './screens/jog.js';
import settings from './screens/settings.js';

const SCREENS = [
  { id: 'home',     icon: '⌂', label: 'Home',             module: home },
  { id: 'workcell', icon: '⊟', label: 'Workcell\nManager', module: workcell },
  { id: 'builder',  icon: '⊞', label: 'Task Builder',      module: builder },
  { id: 'writer',   icon: '▤', label: 'Task Writer',       module: writer },
  { id: 'status',   icon: '◉', label: '상태 Status',        module: statusScreen },
  { id: 'jog',      icon: '✛', label: '조그 Jog',           module: jog },
  { id: 'settings', icon: '⚙', label: '설정 Settings',      module: settings },
];

const view = document.getElementById('view');
const rail = document.getElementById('rail');
let current = null;

let railChip = null;
let railChipText = null;

let railMarker = null;

function buildRail() {
  clear(rail);
  // 선택 표시를 항목마다 켜고 끄면 화면이 툭툭 끊긴다. 하나짜리 알약을
  // 활성 항목 위치로 옮겨서 미끄러지듯 따라가게 한다.
  railMarker = h('div.rail-marker');
  rail.appendChild(railMarker);

  for (const screen of SCREENS) {
    const btn = h('button.rail-item', {
      dataset: { id: screen.id },
      onclick: () => { location.hash = '#/' + screen.id; },
    },
      h('span.rail-label', screen.label.replace('\n', ' ')));
    rail.appendChild(btn);
  }

  railChipText = h('span', '연결 확인 중');
  railChip = h('div.chip', h('i.dot'), railChipText);
  const footer = h('div.rail-footer', railChip);
  rail.appendChild(footer);
}

function moveRailMarker(activeEl) {
  if (!railMarker || !activeEl) return;
  railMarker.style.height = `${activeEl.offsetHeight}px`;
  railMarker.style.transform = `translateY(${activeEl.offsetTop}px)`;
  railMarker.style.opacity = '1';
}

function route() {
  const id = (location.hash.replace('#/', '') || 'home').split('?')[0];
  const screen = SCREENS.find((s) => s.id === id) || SCREENS[0];

  let activeEl = null;
  for (const item of rail.querySelectorAll('.rail-item')) {
    const on = item.dataset.id === screen.id;
    item.classList.toggle('is-active', on);
    if (on) activeEl = item;
  }
  moveRailMarker(activeEl);

  if (current && current.unmount) {
    try { current.unmount(); } catch (e) { console.error('[route] unmount 오류', e); }
  }
  clear(view);
  current = screen.module;
  try {
    screen.module.mount(view);
  } catch (e) {
    console.error('[route] mount 오류', e);
    view.appendChild(h('div.hint.danger', `화면을 그리지 못했습니다: ${e.message}`));
  }
  document.title = `DITTO · ${screen.label.replace('\n', ' ')}`;
}

// --- 상단바 ---
const els = {
  taskName: document.getElementById('topbar-task-name'),
  robot: document.getElementById('topbar-robot'),
  gripOpen: document.getElementById('btn-grip-open'),
  gripClose: document.getElementById('btn-grip-close'),
};

function paintTopbar(snapshot) {
  if (!snapshot) return;
  const proc = snapshot.process?.robot;
  const status = snapshot.status || {};
  const robot = snapshot.robot || {};

  els.taskName.textContent = proc?.running
    ? `${proc.meta?.label || proc.exe} 실행 중`
    : (status.phase && status.phase !== 'IDLE' ? status.status_text || status.phase : '대기 중');

  if (railChip) {
    railChip.classList.remove('is-busy', 'is-error');
    if (!state.connected) {
      railChip.classList.add('is-error');
      railChipText.textContent = 'API 연결 끊김';
    } else if (proc?.running) {
      railChip.classList.add('is-busy');
      railChipText.textContent = `실행 중 / ${proc.exe}`;
    } else {
      railChipText.textContent = '연결됨 / 대기 중';
    }
  }

  els.robot.textContent = `${robot.id || '-'} · ${robot.model || '-'} · ${robot.mode || '-'} · ${robot.host || '-'}`;

  // 작업이 도구를 쥐고 있는 동안의 수동 개폐는 백엔드가 409로 막는다.
  // 버튼을 미리 잠가서 그 이유를 눌러보기 전에 알린다.
  if (!gripBusy) {   // 명령이 나가 있는 동안에는 setGripBusy가 버튼을 관리한다
    const busyLabel = proc?.running ? (proc.meta?.label || proc.exe) : null;
    for (const btn of [els.gripOpen, els.gripClose]) {
      btn.disabled = !!busyLabel;
      btn.title = busyLabel
        ? `'${busyLabel}' 실행 중에는 그리퍼를 직접 여닫을 수 없습니다. STOP 후 사용하세요.`
        : (btn === els.gripOpen ? '그리퍼 열기 (110 mm)' : '그리퍼 닫기 (0 mm)');
    }
  }
}

// --- 그리퍼 개폐 ---
// 조그처럼 별도 화면에 두지 않고 상단바에 둔다. 도구를 문 채 작업이 멈췄을 때
// 화면을 옮기지 않고 바로 풀 수 있어야 하기 때문이다.
let gripBusy = false;

function setGripBusy(on) {
  gripBusy = on;
  for (const btn of [els.gripOpen, els.gripClose]) {
    btn.classList.toggle('is-busy', on);
    btn.disabled = on;
  }
}

async function grip(action) {
  if (gripBusy) return;
  setGripBusy(true);
  try {
    const res = await api.post(`/api/gripper/${action}`);
    const width = res?.width_mm != null ? ` (${res.width_mm.toFixed(1)} mm)` : '';
    if (res?.settled === false) {
      toast(`명령은 보냈지만 모션 완료 신호를 받지 못했습니다${width}.`, '', '그리퍼');
    } else {
      toast(`그리퍼 ${action === 'open' ? '열림' : '닫힘'}${width}`, 'ok');
    }
  } catch {
    /* 실패 사유는 api.js가 토스트로 띄운다 */
  } finally {
    setGripBusy(false);
    paintTopbar(state.snapshot);
  }
}

els.gripOpen.onclick = () => grip('open');
els.gripClose.onclick = () => grip('close');

// --- 전역 버튼 ---
document.getElementById('btn-refresh').onclick = () => {
  refresh();
  route();
  toast('화면을 새로 읽었습니다.', 'ok');
};

document.getElementById('btn-stop').onclick = async () => {
  const proc = state.snapshot?.process?.robot;
  if (!proc?.running) {
    toast('정지할 로봇 프로세스가 없습니다.');
    return;
  }
  const ok = await modal({
    title: '실행 중인 작업을 정지합니다',
    sub: `${proc.meta?.label || proc.exe} (${fmt.elapsed(proc.elapsed_sec)} 경과)`,
    body: h('div.hint.danger',
      '프로세스 그룹에 SIGINT → SIGTERM → SIGKILL 순으로 신호를 보냅니다. ' +
      '로봇은 현재 동작을 마치는 지점에서 멈추며, 즉시 정지가 필요하면 물리 비상정지 버튼을 사용하세요.'),
    confirmText: '정지',
    danger: true,
  });
  if (!ok) return;
  await api.post('/api/status/stop');
  toast('정지 신호를 보냈습니다.', 'ok');
  refresh();
};

document.getElementById('brand').onclick = () => { location.hash = '#/home'; };

// --- 부팅 ---
// 화면 전환은 잘라 붙이지 않고 넘긴다. View Transition을 쓰면 브라우저가
// 전/후 스냅샷을 떠서 섞어주므로, 우리 쪽 라우터 코드는 그대로 두면 된다.
// 미지원 브라우저(구형 Firefox 등)에서는 그냥 즉시 교체된다 - 기능은 동일.
const reducedMotion = window.matchMedia('(prefers-reduced-motion: reduce)');

function navigate() {
  if (document.startViewTransition && !reducedMotion.matches) {
    document.startViewTransition(() => route());
  } else {
    route();
  }
}

buildRail();
subscribe(paintTopbar);
connect();
window.addEventListener('hashchange', navigate);
route();
// 폰트/레이아웃이 자리 잡은 뒤 마커 위치를 다시 맞춘다 (첫 계산이 이르면 어긋난다)
window.addEventListener('load', () => route());

// 백엔드가 살아있는지 최초 1회 확인 (SSE만으로는 첫 진입 실패를 못 알린다)
api.get('/api/health', { quiet: true }).catch(() => {
  toast('백엔드(/api/health)에 연결할 수 없습니다. ros2 run ditto_ui ui_server 가 떠 있는지 확인하세요.',
    'error', '연결 실패');
});
