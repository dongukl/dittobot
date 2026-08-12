// Home - 상태 밴드(모드·실행 커서) / 스킬 선택 + 실행 / 워크셀 / 조인트·음성 / 작업현황
//
// 화면 위에서 아래로 "지금 어떤 상태인가 -> 무엇을 실행할 것인가 -> 실행" 순으로 읽히게 짠다.
// 상태 밴드는 bento 밖에 둔다. 타일이 아니라 어느 화면에서든 사라지면 안 되는 머리말이다.

import { api, modal, toast } from '../api.js';
import { refresh, state, subscribe } from '../bus.js';
import { badge, card, clear, fmt, h } from '../dom.js';
import { isFailure, PHASE_KO, PHASES, resolvePhase } from '../phases.js';

const STORAGE_KEY = 'ditto.selectedSkill';

let unsub = null;
let skills = [];
let selectedId = localStorage.getItem(STORAGE_KEY) || null;
let history = null;
let workcell = null;
const refs = {};

function selected() {
  return skills.find((s) => s.skill_id === selectedId) || skills[0] || null;
}

function isRealMode() {
  return String(state.snapshot?.robot?.mode || '').toLowerCase() === 'real';
}

// --- 상태 밴드 : 모드 + 실행 커서 + 상태 문구 ---
// OmniCore가 모드/속도/모터를 어느 화면에서도 숨기지 않는 것과 같은 자리.
// 가운데 트랙은 PolyScope의 실행 커서 역할 - 지금 6단계 중 어디인지 눈으로 보여준다.
function statusBand() {
  const snap = state.snapshot || {};
  const st = snap.status || {};
  const robot = snap.robot || {};
  const real = isRealMode();
  const ph = resolvePhase(st.phase);
  // DONE은 실패에도 쓰인다. 초록 '완료'로 끝내면 실패를 성공으로 읽는다.
  const failed = ph.cursor === PHASES.length - 1 && isFailure(st.status_text);
  const running = !!snap.process?.robot?.running;

  const track = h('div.phases', ...PHASES.map((p, i) => {
    const here = i === ph.cursor;
    return h('div.phase'
      + (i < ph.cursor ? '.done' : '')
      + (here ? '.current' : '')
      + (here && ph.moving ? '.is-moving' : '')
      + (here && failed ? '.is-fail' : ''),
      h('i.bulb'),
      h('span', PHASE_KO[p] || p));
  }));

  return h('section.statusband' + (real ? '.is-real' : '.is-virtual'),
    h('div.statusband-mode',
      h('div.mode-pill', h('i.mode-dot'), real ? '실물 / REAL' : '가상 / VIRTUAL'),
      h('div.statusband-robot.mono',
        `${robot.id || '—'} · ${robot.model || '—'} · ${robot.host || '—'}`)),

    h('div.statusband-track', track),

    h('div.statusband-text' + (failed ? '.is-fail' : ''),
      h('div.statusband-phase',
        failed ? '실패' : ph.label,
        running || ph.moving ? h('i.pulse') : null),
      // stale이라고 status_text를 덮어쓰면 안 된다. 실패 사유가 거기 들어 있다.
      h('div.statusband-note',
        (st.stale ? '오래된 상태 · ' : '') + (st.status_text || '실행 중인 노드가 없습니다.'))));
}

// --- 스킬 선택 : 드롭다운이 아니라 집어 드는 카드 (Franka Desk) ---
function skillPanel() {
  if (!skills.length) {
    return card('실행할 스킬 / Canonical skill', { note: 'skills/canonical' },
      h('div.empty', 'canonical 스킬이 없습니다. Task Writer에서 시연을 스킬로 만들어 주세요.'),
      h('div.btn-row', { style: { marginTop: '16px' } },
        h('button.btn.sm.outline', { onclick: () => { location.hash = '#/writer'; } }, '새 시연 녹화')));
  }

  const active = selected();
  const strip = h('div.skill-strip', ...skills.map((s) => {
    const pass = !!s.fidelity?.pass;
    return h('button.skill-card' + (s.skill_id === active?.skill_id ? '.is-active' : ''), {
      onclick: () => {
        selectedId = s.skill_id;
        localStorage.setItem(STORAGE_KEY, selectedId);
        paint();
      },
    },
      h('div.skill-card-top',
        h('span.skill-card-task', s.task || '—'),
        badge(pass ? 'PASS' : 'FAIL', pass ? 'pass' : 'fail')),
      h('div.skill-card-name', s.skill_id),
      h('div.skill-card-meta.mono',
        `${s.tool_label || '-'} · ${s.segment_count} seg · ${fmt.num(s.duration_sec, 1)}s`));
  }));

  return card('실행할 스킬 / Canonical skill', {
    note: `${skills.length}개`,
    actions: h('button.btn.sm.ghost', { onclick: () => { location.hash = '#/builder'; } }, '시퀀스로 조합'),
  },
    strip,
    active ? h('div.skill-facts',
      fact('프로그램 라인', `${active.segment_count} seg`),
      fact('도구 / Tool', active.tool_label || '—'),
      fact('타깃 / Target', active.target || '—'),
      fact('타깃 모드', active.target_mode || '—'),
      fact('위치 RMSE', active.fidelity?.position_rmse_mm != null
        ? `${fmt.num(active.fidelity.position_rmse_mm, 2)} mm` : '—')) : null);
}

function fact(label, value) {
  return h('div.skill-fact', h('div.skill-fact-label', label), h('div.skill-fact-value', String(value)));
}

// --- 실행 : 못 누를 때는 반드시 이유를 같이 보여준다 ---
// 백엔드(task.py)가 거절하는 조건을 프론트에서 미리 말로 풀어 쓴다.
// 회색 버튼만 남기면 사용자는 왜 막혔는지 알 방법이 없다.
function runGate() {
  const skill = selected();
  const proc = state.snapshot?.process?.robot;

  if (!skill) {
    return { ok: false, title: '실행할 스킬 없음', detail: 'Task Writer에서 시연을 녹화해 스킬로 만드세요.' };
  }
  if (proc?.running) {
    return {
      ok: false,
      title: `이미 실행 중 · ${proc.exe}`,
      detail: '로봇 슬롯은 하나입니다. 상단 STOP으로 정지한 뒤 다시 실행하세요.',
    };
  }
  if (!skill.fidelity?.pass) {
    const rmse = skill.fidelity?.position_rmse_mm;
    return {
      ok: false,
      title: 'fidelity 검증 실패',
      detail: `재현 오차가 기준을 넘어 실행이 막혀 있습니다${
        rmse != null ? ` (위치 RMSE ${fmt.num(rmse, 2)} mm)` : ''}. Task Writer에서 다시 만드세요.`,
    };
  }
  return { ok: true, title: `${skill.task} · ${skill.tool_label || '-'}`, detail: null };
}

function runPanel() {
  const skill = selected();
  const gate = runGate();
  const real = isRealMode();

  return h('section.run-panel' + (gate.ok ? '' : '.is-blocked'),
    h('div.run-panel-label', '음성 없이 직접 실행'),
    h('button.run-btn', {
      disabled: !gate.ok,
      onclick: () => runSkill(skill),
    }, h('span.glyph', '▶'), h('span', '실행 / RUN')),

    gate.ok
      ? h('div.run-gate.ok',
          h('div.run-gate-title.mono', gate.title),
          h('div.run-gate-detail', real
            ? '실물 로봇이 움직입니다. 작업 반경과 비상정지를 확인하세요.'
            : '가상 모드 — 실제 로봇은 움직이지 않습니다.'))
      : h('div.run-gate.blocked',
          h('div.run-gate-title', gate.title),
          h('div.run-gate-detail', gate.detail)));
}

async function runSkill(skill) {
  if (!skill) return;
  const real = isRealMode();
  const ok = await modal({
    title: real ? '스킬을 실물 로봇에서 실행합니다' : '스킬을 가상 모드로 실행합니다',
    sub: `${skill.skill_id} · task=${skill.task} · tool=${skill.tool_label}`,
    body: h('div',
      h(real ? 'div.hint.danger' : 'div.hint.info',
        real
          ? 'task_executor가 도구 인식 → 파지 → 궤적 실행 순으로 로봇을 움직입니다. ' +
            '작업 반경에 사람이 없는지, 비상정지 버튼이 손에 닿는지 확인하세요.'
          : 'robot_mode가 virtual입니다. 실제 로봇은 움직이지 않고 노드만 실행됩니다.'),
      h('p', { style: { fontSize: '13px', color: 'var(--ink-dim)', marginBottom: 0 } },
        `실행 명령: ros2 run ditto_system task_executor --task ${skill.task} --tool ${skill.tool}`)),
    confirmText: '실행',
    danger: real,
  });
  if (!ok) return;
  try {
    await api.post('/api/task/run', { skill_id: skill.skill_id });
    toast('task_executor를 시작했습니다.', 'ok');
    refresh();
  } catch { /* 토스트는 api가 띄운다 */ }
}

// --- 워크셀 타일 ---
// 큰 글씨 자리에는 "무엇인지"를 넣는다. 개수(1, 1, 3, 2)는 정보량이 거의 없어서
// 40px을 줄 이유가 없다.
function tiles() {
  const w = workcell;
  const cfg = w?.robot.detail.config;
  const defs = [
    ['로봇 / Robot', 'var(--primary)',
      cfg ? String(cfg.robot_model).toUpperCase() : '—',
      cfg ? `${cfg.robot_id} · ${cfg.robot_host}:${cfg.robot_port}` : '—',
      'workcell'],
    ['엔드이펙터 / EE', 'var(--teal)',
      w?.end_effector.detail.name || '—',
      w ? `TCP z ${w.end_effector.detail.tcp_z_mm} mm · 개폐 0–${w.end_effector.detail.width_mm.max} mm` : '—',
      'workcell'],
    ['작업기계 / Tools', 'var(--amber)',
      w ? `${w.tools.count}종` : '—',
      w ? w.tools.detail.tools.map((t) => t.id).join(' · ') : '—',
      'workcell'],
    ['주변장치 / I/O', 'var(--slate)',
      w ? (w.peripherals.detail.mic.running ? '음성 ON' : '음성 OFF') : '—',
      w ? `RealSense D435 · wakeword ${w.peripherals.detail.mic.wakeword}` : '—',
      'workcell'],
  ];
  return h('div.cols-4', ...defs.map(([title, color, value, desc, hash]) =>
    h('button.card.tile-card', { onclick: () => { location.hash = '#/' + hash; } },
      h('div.tile',
        h('div.tile-head', h('i.dot', { style: { background: color } }), title),
        h('div.tile-value.text', String(value)),
        h('div.tile-desc', desc)))));
}

// --- 조인트 / RViz ---
function jointCard() {
  const jog = state.snapshot?.jog || {};
  const joints = jog.joint_positions_deg;
  const live = !!joints;

  const grid = h('div.joint-grid', ...Array.from({ length: 6 }, (_, i) =>
    h('div.joint' + (live ? '.is-live' : ''),
      h('div.joint-name', `joint_${i + 1}`),
      h('div.joint-value', live ? `${fmt.num(joints[i], 1)}°` : '—'))));

  return card('조인트 / Joints', {
    note: live ? '/dsr01/joint_states · 2 Hz' : '조그 서버 미실행',
    actions: h('button.btn.sm.ghost', { onclick: () => { location.hash = '#/jog'; } }, '조그 화면'),
  },
    grid,
    live ? null : h('div.card-note', { style: { marginTop: '12px' } },
      '조그 화면에서 조그 서버를 켜면 실제 조인트 값이 여기에 들어옵니다.'),
    h('div.rviz-slot', { style: { marginTop: '14px' } },
      h('span.mono', 'RViz 스트림 자리 · dsr_bringup2_rviz / m0609')));
}

// --- 음성 : 이 시스템의 메인 입력 ---
// 말로 시켜서 로봇이 하는 것이 제품의 본체다. 스킬 선택 + RUN은 음성이 안 될 때의
// 우회로이자 디버그 경로이므로, 화면 맨 위·전폭은 음성이 가져간다.
const VOICE_UI = {
  off: {
    label: '음성 인식 꺼짐',
    hint: '아래에서 음성 루프를 시작하면 말로 로봇을 부를 수 있습니다.',
    tone: 'off',
  },
  listening_for_wakeword: {
    label: '웨이크워드 대기 중',
    hint: '“Hello Rokey” 라고 부르세요.',
    tone: 'wait',
  },
  recording: {
    label: '명령을 듣는 중',
    hint: '지금 말하세요.',
    tone: 'rec',
  },
  processing: {
    label: '인식 · 의도 분석 중',
    hint: 'Whisper STT → intent 추출을 하고 있습니다.',
    tone: 'proc',
  },
  done: {
    label: '명령 인식 완료',
    hint: 'task_executor가 이어서 실행합니다.',
    tone: 'done',
  },
};

const VOICE_EXAMPLES = [
  { say: '망치 가져와', does: 'bring · hammer' },
  { say: '망치질 해줘', does: 'hammering · hammer' },
  { say: '솔질 해줘', does: 'brushing · brush' },
  { say: '조여줘', does: 'tightening · wrench' },
  { say: '풀어줘', does: 'loosening · wrench' },
];

function voiceHero() {
  const snap = state.snapshot || {};
  const voice = snap.voice || {};
  const voiceProc = snap.process?.voice;
  const robotProc = snap.process?.robot;
  // 음성 노드가 죽어 있으면 voice_status.json은 마지막 상태 그대로 남는다.
  // 프로세스가 실제로 살아있을 때만 그 상태를 신뢰한다.
  const stateKey = voiceProc?.running ? (voice.state || 'off') : 'off';
  const ui = VOICE_UI[stateKey] || VOICE_UI.off;
  const loopOn = !!robotProc?.running && robotProc.exe === 'task_executor';
  const wakeword = workcell?.peripherals?.detail?.mic?.wakeword || 'hello_rokey';

  const orb = h('div.voice-orb.tone-' + ui.tone,
    h('i.voice-ring'), h('i.voice-ring.d2'),
    h('span.voice-orb-glyph', '🎙'));

  const intent = voice.intent || null;
  const chips = intent
    ? h('div.voice-chips',
        intent.task ? h('span.voice-chip.is-task', intent.task) : null,
        intent.tool ? h('span.voice-chip.is-tool', intent.tool) : null)
    : null;

  const transcriptBox = h('div.voice-said',
    h('div.voice-said-label', voice.transcript ? '인식된 명령' : '아직 인식된 명령이 없습니다'),
    voice.transcript
      ? h('div.voice-said-text', `“${voice.transcript}”`)
      : h('div.voice-said-text.is-empty', '“Hello Rokey” 이후에 말한 내용이 여기에 표시됩니다'),
    chips);

  const examples = h('div.voice-examples',
    ...VOICE_EXAMPLES.map((e) => h('div.voice-example',
      h('span.voice-example-say', `“${e.say}”`),
      h('span.voice-example-does.mono', e.does))));

  return h('section.card.voice-hero' + (loopOn ? '.is-live' : ''),
    h('div.voice-hero-head',
      h('h2.voice-hero-title', '음성 명령 / Voice Command'),
      h('span.voice-hero-sub.mono', `wakeword ${wakeword}`),
      h('span.spacer'),
      badge(stateKey, stateKey === 'off' ? '' : 'running')),

    h('div.voice-hero-body',
      h('div.voice-hero-left', orb),
      h('div.voice-hero-main',
        h('div.voice-state-label', ui.label, loopOn ? h('i.pulse') : null),
        h('div.voice-state-hint', ui.hint),
        transcriptBox),
      h('div.voice-hero-side',
        loopOn
          ? h('button.btn.danger.voice-cta', {
              onclick: async () => {
                await api.post('/api/status/stop');
                await api.post('/api/system/voice/stop');
                toast('음성 루프를 정지했습니다.', 'ok');
                refresh();
              },
            }, '음성 루프 정지')
          : h('button.btn.primary.voice-cta', {
              disabled: !!robotProc?.running,
              onclick: () => startVoiceLoop(),
            }, robotProc?.running ? `${robotProc.exe} 실행 중` : '음성 루프 시작'),
        voiceProc?.running
          ? h('button.btn.outline', {
              onclick: async () => {
                await api.post('/api/system/voice/stop');
                toast('음성 노드를 정지했습니다.', 'ok');
                refresh();
              },
            }, '음성만 정지')
          : h('button.btn.outline', {
              onclick: async () => {
                await api.post('/api/system/voice/start');
                toast('get_keyword를 시작했습니다. 로봇은 움직이지 않습니다.', 'ok');
                refresh();
              },
            }, '음성만 켜기 (로봇 X)'),
        h('button.btn.ghost.sm', { onclick: () => { location.hash = '#/status'; } }, '상태 화면'))),

    examples);
}

async function startVoiceLoop() {
  const real = isRealMode();
  const ok = await modal({
    title: '음성 루프를 시작합니다',
    sub: 'get_keyword(웨이크워드·STT) + task_executor(실행)',
    body: h('div',
      h(real ? 'div.hint.danger' : 'div.hint.info',
        real
          ? '“Hello Rokey” 이후 말한 명령을 로봇이 즉시 수행합니다. 도구 인식 → 파지 → 궤적 실행 ' +
            '순으로 실물이 움직이므로, 작업 반경에 사람이 없는지와 비상정지 위치를 확인하세요.'
          : 'robot_mode가 virtual입니다. 실제 로봇은 움직이지 않고 노드만 실행됩니다.'),
      h('div', { style: { fontSize: '13px', color: 'var(--ink-dim)' } },
        VOICE_EXAMPLES.map((e) => `“${e.say}”`).join('  ·  '))),
    confirmText: '시작',
    danger: real,
  });
  if (!ok) return;
  try {
    await api.post('/api/task/voice-loop', {});
    toast('음성 루프를 시작했습니다. “Hello Rokey” 라고 부르세요.', 'ok');
    refresh();
  } catch { /* 토스트는 api가 띄운다 */ }
}

// --- 작업현황 차트 ---
function chart() {
  const box = h('div');
  if (!history) {
    box.appendChild(h('div.empty', '실행 이력을 불러오는 중…'));
    return box;
  }
  const days = history.days || [];
  const peak = Math.max(1, ...days.map((d) => Math.max(d.success, d.failed)));
  // 건수는 정수라 눈금도 정수여야 한다. 최대값이 작으면 눈금 수를 줄여 라벨 중복을 막는다.
  const ticks = Math.min(4, peak);
  const max = Math.ceil(peak / ticks) * ticks;
  const W = 720, H = 230, padL = 34, padB = 28, padT = 10;
  const plotW = W - padL - 10, plotH = H - padB - padT;
  const slot = plotW / Math.max(days.length, 1);
  const barW = Math.min(26, slot / 3);

  const parts = [];
  // y축 눈금
  for (let i = 0; i <= ticks; i++) {
    const value = (max / ticks) * i;
    const y = padT + plotH - (plotH * i) / ticks;
    parts.push(`<line x1="${padL}" y1="${y}" x2="${W - 10}" y2="${y}" stroke="#e2e8f0"/>`);
    parts.push(`<text x="${padL - 8}" y="${y + 4}" font-size="11" fill="#94a3b8" text-anchor="end">${value}</text>`);
  }
  days.forEach((d, i) => {
    const cx = padL + slot * i + slot / 2;
    const hs = (d.success / max) * plotH;
    const hf = (d.failed / max) * plotH;
    // 막대 색은 범례(--teal / --amber)와 같은 값이어야 한다.
    parts.push(`<rect x="${cx - barW - 2}" y="${padT + plotH - hs}" width="${barW}" height="${hs}" rx="3" fill="#10b981"/>`);
    parts.push(`<rect x="${cx + 2}" y="${padT + plotH - hf}" width="${barW}" height="${hf}" rx="3" fill="#f59e0b"/>`);
    parts.push(`<text x="${cx}" y="${H - 8}" font-size="11" fill="#94a3b8" text-anchor="middle">${d.date.slice(5)}</text>`);
  });

  box.appendChild(h('svg.chart', {
    viewBox: `0 0 ${W} ${H}`,
    role: 'img',
    'aria-label': '일자별 실행 성공·실패 건수',
    html: parts.join(''),
  }));
  if (!days.some((d) => d.success || d.failed)) {
    box.appendChild(h('div.card-note', { style: { textAlign: 'center' } },
      '아직 UI로 실행한 이력이 없습니다. 실행하면 .runtime/run_log.jsonl에 쌓입니다.'));
  }
  return box;
}

function historyCard() {
  const total = history?.total || {};
  return card('작업현황 / Run history', {
    note: '.runtime/run_log.jsonl · 최근 7일',
    actions: h('div.chart-legend',
      h('span', h('i', { style: { background: 'var(--teal)' } }), `성공 ${total.success ?? 0}`),
      h('span', h('i', { style: { background: 'var(--amber)' } }), `실패 ${total.failed ?? 0}`)),
  }, chart());
}

// --- 조립 ---
function paint() {
  if (!refs.root) return;

  clear(refs.band).appendChild(statusBand());
  clear(refs.bento);

  // 순서 = 중요도. 음성이 메인 입력이라 상태 밴드 바로 아래 전폭을 차지하고,
  // 스킬 선택 + RUN은 그 아래 "음성 없이 직접 실행" 보조 경로로 내려간다.
  const voiceEl = voiceHero();
  voiceEl.classList.add('bento-span-12');

  const skillEl = skillPanel();
  skillEl.classList.add('bento-span-8');

  const runEl = runPanel();
  runEl.classList.add('bento-span-4');

  const tilesEl = tiles();
  tilesEl.classList.add('bento-span-12');

  const jointEl = jointCard();
  jointEl.classList.add('bento-span-6');

  const histEl = historyCard();
  histEl.classList.add('bento-span-6');

  refs.bento.append(voiceEl, skillEl, runEl, tilesEl, jointEl, histEl);
}

async function load() {
  try {
    const [skillsRes, historyRes, workcellRes] = await Promise.all([
      api.get('/api/skills/canonical'),
      api.get('/api/task/history/summary?days=7'),
      api.get('/api/workcell'),
    ]);
    skills = skillsRes.skills || [];
    history = historyRes;
    workcell = workcellRes;
    if (!skills.some((s) => s.skill_id === selectedId)) selectedId = skills[0]?.skill_id || null;
  } catch { /* 토스트로 이미 알림 */ }
  paint();
}

export default {
  title: 'Home',
  mount(root) {
    refs.root = h('div.screen');
    refs.band = h('div');
    refs.bento = h('div.bento-grid');
    refs.root.append(refs.band, refs.bento);
    root.appendChild(refs.root);
    paint();
    load();
    unsub = subscribe(() => paint());
  },
  unmount() {
    if (unsub) unsub();
    unsub = null;
    refs.root = null;
  },
};
