// 조그 - jog_server(:8020) 프록시. 안전 3체크를 통과해야 축 버튼이 열린다.

import { api, modal, toast } from '../api.js';
import { refresh, state, subscribe } from '../bus.js';
import { badge, card, clear, fmt, h, kv } from '../dom.js';

const CHECKS = [
  ['workspace_cleared', '작업 반경 내 사람·장애물 없음'],
  ['estop_ready', '비상정지 버튼 손에 닿는 위치'],
  ['acknowledge_direct_motion', '버튼 조작 시 로봇이 즉시 움직임을 인지'],
];
const STEPS = [1, 5, 10];

// 자세 프리셋.
// task_executor / dense_replay / robot_replay가 모두 HOME_JOINT_DEG = [0,0,90,0,90,0]을
// 시작·복귀 자세로 쓴다. 조그로 틀어놓은 뒤 그 값으로 되돌릴 방법이 UI에 없어서
// (축마다 ±를 눌러 맞춰야 했다) movej 한 번으로 가는 경로를 둔다.
const POSE_PRESETS = [
  {
    id: 'home',
    label: '홈 자세 / Home',
    deg: [0, 0, 90, 0, 90, 0],
    note: 'task_executor · dense_replay 기준 자세',
  },
];

let unsub = null;
let jog = null;
let limits = null;
let step = 5;
let checked = { workspace_cleared: false, estop_ready: false, acknowledge_direct_motion: false };
let moving = false;
const refs = {};

function serverRunning() {
  const proc = state.snapshot?.process?.robot;
  return !!(proc?.running && proc.exe === 'jog_server');
}

function joints() {
  return jog?.joint_positions_deg || state.snapshot?.jog?.joint_positions_deg || null;
}

function jointLimits() {
  return jog?.capabilities?.joint_limits_deg || limits || [];
}

async function loadJog() {
  try {
    jog = await api.get('/api/jog/status', { quiet: true });
  } catch {
    jog = null;
  }
  paint();
}

async function move(index, delta) {
  const current = joints();
  if (!current) return;
  return moveTo(index, current[index] + delta);
}

async function moveTo(index, deg) {
  const current = joints();
  if (!current) return;
  const target = current.slice();
  target[index] = Number(deg.toFixed(3));

  const limit = jointLimits()[index];
  if (limit && (target[index] < limit.minimum || target[index] > limit.maximum)) {
    toast(`joint_${index + 1} 목표각 ${target[index]}°가 리밋(${limit.minimum}~${limit.maximum})을 벗어납니다.`, 'error');
    return;
  }

  moving = true;
  paint();
  try {
    jog = await api.post('/api/jog/movej', { target_joint_positions_deg: target });
    jog.server_running = true;
  } finally {
    moving = false;
    paint();
  }
}

// 프리셋 이동은 단축 조그와 성격이 다르다. 6축이 동시에 크게 움직이므로
// ± 버튼처럼 즉시 실행하지 않고 어느 축이 얼마나 도는지 보여준 뒤 확인을 받는다.
async function moveToPose(preset) {
  const current = joints();
  if (!current) return;

  const lims = jointLimits();
  for (let i = 0; i < 6; i++) {
    const limit = lims[i];
    if (limit && (preset.deg[i] < limit.minimum || preset.deg[i] > limit.maximum)) {
      toast(`joint_${i + 1} 목표각 ${preset.deg[i]}°가 리밋(${limit.minimum}~${limit.maximum})을 벗어납니다.`, 'error');
      return;
    }
  }

  const deltas = preset.deg.map((d, i) => d - current[i]);
  const maxDelta = Math.max(...deltas.map((d) => Math.abs(d)));

  const ok = await modal({
    title: `${preset.label}로 이동합니다`,
    sub: `6축 동시 이동 · 최대 회전 ${fmt.num(maxDelta, 1)}° · 10 deg/s`,
    body: h('div',
      h('div.hint.danger',
        '한 축씩 움직이는 ± 조그와 달리 6축이 한 번에 돕니다. ' +
        '작업 반경에 사람·장애물이 없는지 다시 확인하세요.'),
      h('div.table-wrap',
        h('table.table',
          h('tr', h('th', '축'), h('th', '현재'), h('th', '목표'), h('th', '변화')),
          ...preset.deg.map((target, i) => h('tr',
            h('td.mono', `joint_${i + 1}`),
            h('td.mono', `${fmt.num(current[i], 1)}°`),
            h('td.mono', `${fmt.num(target, 1)}°`),
            h('td.mono', { class: Math.abs(deltas[i]) >= 0.05 ? 'em' : '' },
              `${deltas[i] >= 0 ? '+' : ''}${fmt.num(deltas[i], 1)}°`)))))),
    confirmText: '이동',
    danger: true,
  });
  if (!ok) return;

  moving = true;
  paint();
  try {
    jog = await api.post('/api/jog/movej', { target_joint_positions_deg: preset.deg });
    jog.server_running = true;
    toast(`${preset.label} 이동 완료`, 'ok');
  } finally {
    moving = false;
    paint();
  }
}

// --- 트랙 드래그 ---
//
// ± 버튼을 여러 번 두드리는 대신 손가락으로 끌어 목표각을 잡는다. 다만 끄는 동안에는
// 로봇을 움직이지 않는다. 실시간으로 movej를 쏘면 요청이 밀리고, 손이 미끄러진 만큼
// 로봇이 따라간다. 손을 떼는 순간 한 번만 명령한다 = 되돌릴 기회가 있는 조작.
let dragJoint = null;   // { index, deg }

function degFromPointer(trackEl, clientX, limit) {
  const r = trackEl.getBoundingClientRect();
  const ratio = Math.max(0, Math.min(1, (clientX - r.left) / r.width));
  return limit.minimum + ratio * (limit.maximum - limit.minimum);
}

function startTrackDrag(e, index, limit, trackEl) {
  if (!jog?.enabled || moving || joints() === null) return;
  e.preventDefault();
  dragJoint = { index, deg: degFromPointer(trackEl, e.clientX, limit) };
  const onMove = (ev) => {
    if (!dragJoint) return;
    dragJoint.deg = degFromPointer(trackEl, ev.clientX, limit);
    paint();
  };
  const onUp = () => {
    window.removeEventListener('pointermove', onMove);
    window.removeEventListener('pointerup', onUp);
    window.removeEventListener('pointercancel', onUp);
    const target = dragJoint;
    dragJoint = null;
    if (!target) { paint(); return; }
    const current = joints();
    // 0.1° 미만이면 그냥 탭한 것으로 본다 (실수로 명령이 나가지 않게)
    if (current && Math.abs(target.deg - current[target.index]) < 0.1) { paint(); return; }
    moveTo(target.index, target.deg);
  };
  window.addEventListener('pointermove', onMove);
  window.addEventListener('pointerup', onUp);
  window.addEventListener('pointercancel', onUp);
  paint();
}

function gateCard() {
  const enabled = !!jog?.enabled;
  const allChecked = CHECKS.every(([key]) => checked[key]);

  const rows = CHECKS.map(([key, label]) =>
    h('label.row', { style: { cursor: 'pointer' } },
      h('input', {
        type: 'checkbox',
        checked: checked[key],
        disabled: enabled || !serverRunning(),
        style: { width: '24px', height: '24px' },
        onchange: (e) => { checked[key] = e.target.checked; paint(); },
      }),
      h('div.row-main', h('div.row-title', label), h('div.row-sub', key))));

  const action = enabled
    ? h('button.btn.block.danger', {
        onclick: async () => {
          jog = await api.post('/api/jog/stop');
          jog.server_running = true;
          checked = { workspace_cleared: false, estop_ready: false, acknowledge_direct_motion: false };
          toast('조그를 비활성화했습니다.', 'ok');
          paint();
        },
      }, '조그 비활성화')
    : h('button.btn.block' + (allChecked && serverRunning() ? '.primary' : ''), {
        disabled: !allChecked || !serverRunning(),
        onclick: async () => {
          jog = await api.post('/api/jog/enable', { ...checked, operator_id: 'pendant' });
          jog.server_running = true;
          toast('조그가 활성화되었습니다. 축 버튼이 열립니다.', 'ok');
          paint();
        },
      }, !serverRunning() ? '조그 서버를 먼저 켜세요'
         : allChecked ? '조그 활성화' : `${CHECKS.filter(([k]) => !checked[k]).length}개 항목 확인 필요`);

  return card('안전 게이트 / Safety gate', { note: '3개 항목을 모두 확인해야 축 버튼이 활성화됩니다.' },
    h('div.list', ...rows),
    h('div', { style: { height: '12px' } }),
    action);
}

function serverCard() {
  const running = serverRunning();
  const proc = state.snapshot?.process?.robot;
  const occupiedByOther = proc?.running && proc.exe !== 'jog_server';

  return card('조그 서버 상태', {
    actions: running
      ? h('button.btn.sm.danger', {
          onclick: async () => { await api.post('/api/jog/server/stop'); jog = null; refresh(); },
        }, '서버 정지')
      : h('button.btn.sm.primary', {
          disabled: occupiedByOther,
          onclick: async () => {
            await api.post('/api/jog/server/start');
            toast('jog_server를 시작했습니다. 브링업 연결 후 조인트가 표시됩니다.', 'ok');
            refresh();
            setTimeout(loadJog, 1500);
          },
        }, '서버 시작'),
  },
    kv([
      ['adapter_name', jog?.adapter_name || 'ditto_system_jog'],
      ['mode', jog?.capabilities?.mode || 'hardware'],
      ['enabled', String(!!jog?.enabled)],
      ['operator_id', jog?.operator_id ?? 'null'],
      ['source', '/dsr01/joint_states'],
    ]),
    occupiedByOther
      ? h('div.hint.danger', { style: { marginTop: '12px' } },
          `로봇 점유 슬롯은 하나입니다. 지금은 '${proc.meta?.label || proc.exe}'가 점유 중이라 조그가 409로 거부됩니다.`)
      : h('div.hint', { style: { marginTop: '12px' } },
          '녹화 · 재현 · task_executor 실행 중에는 조그를 켤 수 없습니다 (같은 로봇 슬롯).'),
    jog && jog.detail && !jog.enabled
      ? h('div.card-note', { style: { marginTop: '10px' } }, jog.detail)
      : null);
}

function axisCard() {
  const current = joints();
  const enabled = !!jog?.enabled && !moving;
  const lims = jointLimits();

  const stepPicker = h('div.segmented',
    h('span', { style: { alignSelf: 'center', marginRight: '4px', color: 'var(--ink-dim)', fontSize: '13px' } }, '스텝'),
    ...STEPS.map((s) => h('button', {
      class: step === s ? 'is-active' : '',
      onclick: () => { step = s; paint(); },
    }, `${s}°`)));

  const pct = (deg, limit) =>
    Math.max(0, Math.min(1, (deg - limit.minimum) / (limit.maximum - limit.minimum))) * 100;

  const rows = Array.from({ length: 6 }, (_, i) => {
    const limit = lims[i] || { minimum: -360, maximum: 360 };
    const value = current ? current[i] : null;
    const dragging = dragJoint?.index === i;
    const shown = dragging ? dragJoint.deg : value;

    const knob = h('div.jog-knob' + (dragging ? '.is-dragging' : ''), {
      style: { left: `${value === null ? 50 : pct(value, limit)}%` },
    });
    // 끄는 동안에는 목표 위치를 따로 표시한다. 현재 위치(knob)는 로봇이 실제로
    // 거기 있다는 뜻이라 손가락을 따라 움직이면 안 된다.
    const ghost = dragging
      ? h('div.jog-ghost', { style: { left: `${pct(dragJoint.deg, limit)}%` } })
      : null;

    const track = h('div.jog-track' + (enabled && value !== null ? '.is-live' : ''),
      ghost, knob);
    if (enabled && value !== null) {
      track.addEventListener('pointerdown', (e) => startTrackDrag(e, i, limit, track));
    }

    return h('div.jog-row' + (dragging ? '.is-dragging' : ''),
      h('div.jog-name', `joint_${i + 1}`),
      h('div',
        h('div.jog-readout',
          h('span.jog-deg', shown === null ? '—' : `${fmt.num(shown, 1)}°`),
          dragging
            ? h('span.jog-delta', `${dragJoint.deg >= value ? '+' : ''}${fmt.num(dragJoint.deg - value, 1)}° · 놓으면 이동`)
            : h('span.jog-limit', `${limit.minimum}° … ${limit.maximum}°`)),
        track),
      h('button.btn.jog-btn', { disabled: !enabled || value === null, onclick: () => move(i, -step) }, '−'),
      h('button.btn.jog-btn', { disabled: !enabled || value === null, onclick: () => move(i, +step) }, '＋'));
  });

  return card('조그 / Jog', {
    note: 'jog_server :8020 · 10 deg/s · 10 deg/s² (수동 조그 보수값)',
    actions: stepPicker,
  },
    moving ? h('div.hint.info', { style: { marginBottom: '10px' } }, '이동 중… movej가 끝날 때까지 기다립니다.') : null,
    !current ? h('div.empty', '조인트 값을 아직 받지 못했습니다. 브링업(/dsr01/joint_states)과 조그 서버를 확인하세요.') : null,
    h('div', ...rows));
}

function presetCard() {
  const current = joints();
  const ready = !!jog?.enabled && !moving && current !== null;

  const rows = POSE_PRESETS.map((p) => {
    const maxDelta = current
      ? Math.max(...p.deg.map((d, i) => Math.abs(d - current[i])))
      : null;
    // 0.5° 미만이면 이미 그 자세다. 굳이 movej를 쏘게 두지 않는다.
    const here = maxDelta !== null && maxDelta < 0.5;

    return h('div.row',
      h('div.row-main',
        h('div.row-title', p.label),
        h('div.row-sub', p.deg.map((d) => `${d}°`).join('  ,  ')),
        h('div.row-sub', { style: { fontFamily: 'var(--font)' } }, p.note)),
      here ? badge('현재 자세', 'pass') : null,
      h('button.btn' + (ready && !here ? '.primary' : ''), {
        disabled: !ready || here,
        onclick: () => moveToPose(p),
      }, here ? '도달함' : '이동'));
  });

  return card('자세 프리셋 / Pose preset', {
    note: 'movej 한 번으로 6축 동시 이동',
  },
    h('div.list', ...rows),
    !serverRunning()
      ? h('div.hint', { style: { marginTop: '12px' } }, '조그 서버를 먼저 켜세요.')
      : !jog?.enabled
        ? h('div.hint', { style: { marginTop: '12px' } },
            '안전 게이트 3개를 확인하고 조그를 활성화해야 이동할 수 있습니다.')
        : null);
}

function paint() {
  if (!refs.root) return;
  clear(refs.left);
  refs.left.append(axisCard(), presetCard());
  clear(refs.right);
  refs.right.append(gateCard(), serverCard());
}

export default {
  title: '조그',
  mount(root) {
    refs.root = h('div.screen');
    refs.left = h('div', { style: { display: 'flex', flexDirection: 'column', gap: '14px' } });
    refs.right = h('div', { style: { display: 'flex', flexDirection: 'column', gap: '14px' } });
    refs.root.append(
      h('div.screen-head',
        h('h1.screen-title', '수동 조그'),
        h('span.screen-sub', '6축 · 안전 3체크'),
        h('span.spacer'),
        badge('로봇 슬롯 점유', 'warn')),
      h('div.cols-2-1', refs.left, refs.right));
    root.appendChild(refs.root);
    paint();
    loadJog();
    unsub = subscribe(() => {
      const fromBus = state.snapshot?.jog;
      if (fromBus?.reachable && !moving) jog = { ...fromBus, server_running: true };
      paint();
    });
  },
  unmount() {
    if (unsub) unsub();
    unsub = null;
    refs.root = null;
  },
};

// 필요 시 리밋만 따로 받아둔다 (조그 서버가 꺼져 있어도 표시할 수 있게)
api.get('/api/workcell/limits', { quiet: true })
  .then((r) => { limits = r.joint_limits_deg; })
  .catch(() => {});
