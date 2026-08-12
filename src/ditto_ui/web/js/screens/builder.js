// Task Builder - canonical 스킬을 순서 시퀀스로 조립하고 저장/실행한다.
// 저장 위치: .runtime/tasks/<name>.json

import { api, modal, toast } from '../api.js';
import { refresh, state, subscribe } from '../bus.js';
import { append, badge, card, clear, fmt, h } from '../dom.js';

const BUILTIN = [
  { kind: 'bring',      label: 'bring (내장)',      desc: '픽업 → 확인 → 손 전달', task: 'bring', tool: 'hammer' },
  { kind: 'place_back', label: '도구 원위치 (내장)', desc: 'place_back=true' },
  { kind: 'home',       label: 'home (내장)',       desc: '홈 포즈 복귀 · 20 deg/s' },
];
const TIME_SCALES = [1.0, 2.0, 3.0, 5.0];

let unsub = null;
let skills = [];
let taskName = localStorage.getItem('ditto.builderTask') || 'handover_demo';
let steps = [];
let selectedIndex = 0;
let dirty = false;
let drag = null;      // 끌고 있는 블록 { from, insertAt, els, rects, shift, ... }
let snapAt = -1;      // 방금 자리 잡은 블록 (찰칵 애니메이션용)
const refs = {};

function stepLabel(step) {
  if (step.kind === 'skill') return step.label || step.skill_id;
  const builtin = BUILTIN.find((b) => b.kind === step.kind);
  return step.label || builtin?.label || step.kind;
}

function stepSub(step) {
  if (step.kind === 'skill') {
    return `skill=${step.skill_id} · time-scale=${fmt.num(step.time_scale, 1)} · ${step.target_mode || '-'}`;
  }
  if (step.kind === 'bring') return `tool=${step.tool || '-'} · confirm=voice · retry=3`;
  if (step.kind === 'place_back') return 'place_back=true';
  return 'vel=20 deg/s';
}

function markDirty() {
  dirty = true;
  paint();
}

// --- 팔레트 ---
function addStep(step) {
  steps.push(step);
  selectedIndex = steps.length - 1;
  snapAt = selectedIndex;          // 새로 붙은 블록도 '찰칵' 한 번
  setTimeout(() => { snapAt = -1; }, SNAP_MS);
  markDirty();
}

function palette() {
  const items = skills.map((s) => h('button.pal-block' + (s.fidelity.pass ? '' : '.is-warn'), {
    onclick: () => addStep({
      kind: 'skill',
      skill_id: s.skill_id,
      task: s.task,
      tool: s.tool,
      time_scale: 3.0,
      target_mode: s.target_mode,
      label: s.task ? s.task[0].toUpperCase() + s.task.slice(1) : s.skill_id,
    }),
  },
    h('div.pal-block-top',
      h('span.pal-kind', s.task || 'skill'),
      badge(s.fidelity.pass ? 'PASS' : 'FAIL', s.fidelity.pass ? 'pass' : 'fail')),
    h('div.pal-block-name.mono', s.skill_id),
    h('div.pal-block-sub', `${s.tool_label || '-'} · ${s.target || '-'} · ${s.segment_count} seg`),
    h('span.pal-add', '＋')));

  const builtins = BUILTIN.map((b) => h('button.pal-block.is-builtin', {
    onclick: () => addStep({ kind: b.kind, task: b.task, tool: b.tool, time_scale: 3.0,
                             label: b.label.replace(' (내장)', '') }),
  },
    h('div.pal-block-top', h('span.pal-kind', '내장 / built-in')),
    h('div.pal-block-name', b.label.replace(' (내장)', '')),
    h('div.pal-block-sub', b.desc),
    h('span.pal-add', '＋')));

  return card('스킬 팔레트', { note: 'canonical' },
    h('div.pal-grid', ...items, ...builtins),
    h('p.card-note', { style: { marginTop: '14px' } },
      '블록을 누르면 시퀀스 끝에 붙습니다. fidelity FAIL 스킬은 실행 시 거부됩니다.'));
}

// --- 시퀀스 (블록 + 자석 스냅) ---
const SNAP_MS = 420;
const BLOCK_GAP = 26;   // .seq의 gap과 같아야 한다 (드래그 시 밀어낼 거리 계산에 쓰임)

function seqBlock(step, i) {
  const el = h('div.seq-block'
    + (i === selectedIndex ? '.is-active' : '')
    + (i === snapAt ? '.is-snapped' : ''), {
    onclick: () => { selectedIndex = i; paint(); },
  },
    h('span.seq-num', String(i + 1).padStart(2, '0')),
    h('div.seq-main',
      h('div.seq-title', stepLabel(step)),
      h('div.seq-sub', stepSub(step))),
    h('button.seq-grip', {
      title: '끌어서 순서 바꾸기',
      onpointerdown: (e) => startDrag(e, i),
      onclick: (e) => e.stopPropagation(),
    }, '⠿'),
    h('button.seq-del', {
      title: '삭제',
      onclick: (e) => {
        e.stopPropagation();
        steps.splice(i, 1);
        selectedIndex = Math.max(0, Math.min(selectedIndex, steps.length - 1));
        markDirty();
      },
    }, '✕'));
  return el;
}

function sequence() {
  refs.seq = h('div.seq', ...steps.map(seqBlock));
  return card('시퀀스', {
    note: `${taskName}.json`,
    actions: steps.length ? h('span.card-note', `${steps.length}블록`) : null,
  },
    steps.length
      ? refs.seq
      : h('div.empty', '왼쪽 팔레트에서 블록을 눌러 붙이세요.'),
    steps.length > 1
      ? h('p.card-note', { style: { marginTop: '14px' } }, '⠿ 를 끌면 순서가 바뀝니다.')
      : null,
    h('button.add-row', { style: { marginTop: '12px' }, onclick: () => { location.hash = '#/writer'; } },
      '＋ 새 스킬 만들기 (Task Writer)'));
}

// --- 드래그 재정렬 ---
//
// 끄는 동안에는 DOM을 다시 그리지 않는다. 다시 그리면 잡고 있던 노드가 사라져서
// 포인터 캡처가 끊긴다. 대신 실제 엘리먼트에 transform만 걸어 자리를 비켜주고,
// 놓을 때 한 번만 배열을 고쳐 다시 그린다. transform에 transition이 걸려 있어서
// 블록들이 스르륵 밀려나며 빈자리가 열린다 = 자석처럼 붙는 느낌.
function startDrag(e, index) {
  if (e.button !== undefined && e.button !== 0) return;
  if (!refs.seq || steps.length < 2) return;
  e.preventDefault();
  e.stopPropagation();

  const els = [...refs.seq.querySelectorAll('.seq-block')];
  const rects = els.map((el) => {
    const r = el.getBoundingClientRect();
    return { top: r.top, h: r.height };
  });

  drag = {
    from: index,
    insertAt: index,
    startY: e.clientY,
    els,
    rects,
    // 블록 높이가 서로 비슷하다는 전제. 구조가 같아서(제목+부제) 실제로 거의 같다.
    shift: rects[index].h + BLOCK_GAP,
  };

  els[index].classList.add('is-dragging');
  refs.seq.classList.add('is-reordering');
  window.addEventListener('pointermove', onDragMove);
  window.addEventListener('pointerup', endDrag);
  window.addEventListener('pointercancel', endDrag);
}

function onDragMove(e) {
  if (!drag) return;
  const dy = e.clientY - drag.startY;
  drag.els[drag.from].style.transform = `translateY(${dy}px) scale(1.03)`;

  // 끌고 있는 블록의 중심이 어느 블록의 중심을 지났는지로 삽입 위치를 정한다
  const center = drag.rects[drag.from].top + dy + drag.rects[drag.from].h / 2;
  let insertAt = drag.from;
  drag.rects.forEach((r, j) => {
    if (j === drag.from) return;
    const c = r.top + r.h / 2;
    if (j < drag.from && center < c) insertAt = Math.min(insertAt, j);
    if (j > drag.from && center > c) insertAt = Math.max(insertAt, j);
  });
  if (insertAt === drag.insertAt) return;

  drag.insertAt = insertAt;
  drag.els.forEach((el, j) => {
    if (j === drag.from) return;
    let t = 0;
    if (j > drag.from && j <= insertAt) t = -drag.shift;
    else if (j < drag.from && j >= insertAt) t = drag.shift;
    el.style.transform = t ? `translateY(${t}px)` : '';
  });
}

function endDrag() {
  if (!drag) return;
  const { from, insertAt, els } = drag;
  els.forEach((el) => { el.style.transform = ''; el.classList.remove('is-dragging'); });
  refs.seq?.classList.remove('is-reordering');
  window.removeEventListener('pointermove', onDragMove);
  window.removeEventListener('pointerup', endDrag);
  window.removeEventListener('pointercancel', endDrag);
  drag = null;

  if (insertAt === from) { selectedIndex = from; paint(); return; }

  const [moved] = steps.splice(from, 1);
  steps.splice(insertAt, 0, moved);
  selectedIndex = insertAt;
  snapAt = insertAt;
  markDirty();
  setTimeout(() => { snapAt = -1; paint(); }, SNAP_MS);
}

// --- 파라미터 ---
function params() {
  const step = steps[selectedIndex];
  if (!step) return card('스텝 파라미터', {}, h('div.empty', '시퀀스에서 스텝을 선택하세요.'));

  const textField = (key, label) => h('div.field',
    h('label', label),
    h('input', { value: step[key] ?? '', oninput: (e) => { step[key] = e.target.value; dirty = true; } }));

  return card('스텝 파라미터', { note: `선택: ${selectedIndex + 1}. ${stepLabel(step)}` },
    step.kind === 'skill' ? h('div.field', h('label', 'skill'), h('input', { value: step.skill_id, readOnly: true })) : null,
    textField('tool', 'tool'),
    step.kind === 'skill' ? h('div.field', h('label', 'target-mode'),
      h('input', { value: step.target_mode ?? '', readOnly: true })) : null,
    h('div.field',
      h('label', 'time-scale'),
      h('div.segmented', ...TIME_SCALES.map((v) => h('button', {
        class: Number(step.time_scale) === v ? 'is-active' : '',
        onclick: () => { step.time_scale = v; markDirty(); },
      }, v.toFixed(1))))),
    h('div.hint', 'time-scale이 낮으면 사람 시연 속도에 가까워집니다. 속도 경고 시 값을 올리세요.'));
}

// --- 액션 ---
async function save() {
  await api.put(`/api/task/${encodeURIComponent(taskName)}`, { name: taskName, steps, note: '' });
  dirty = false;
  localStorage.setItem('ditto.builderTask', taskName);
  toast(`${taskName} 시퀀스를 저장했습니다.`, 'ok');
  paint();
}

async function run() {
  if (!steps.length) { toast('시퀀스가 비어 있습니다.'); return; }
  if (dirty) await save();
  const first = steps[0];
  const ok = await modal({
    title: '시퀀스를 실행합니다',
    sub: `${taskName} · 첫 스텝: ${stepLabel(first)}`,
    body: h('div',
      h('div.hint.danger', '실물 로봇이 움직입니다. 작업 반경과 비상정지 버튼을 확인하세요.'),
      h('div.hint.info', { style: { marginTop: '10px' } },
        'task_executor는 자체 상태기계(픽업 → 확인 → 핸드오버)를 갖고 있어, 현재는 시퀀스의 첫 스텝을 ' +
        '--task/--tool로 넘겨 실행합니다. 나머지 스텝은 저장만 됩니다.')),
    confirmText: '실행', danger: true,
  });
  if (!ok) return;
  await api.post('/api/task/run', { name: taskName });
  toast('task_executor를 시작했습니다.', 'ok');
  refresh();
}

function paint() {
  if (!refs.root) return;
  // 끄는 중에 SSE가 들어와 다시 그리면 잡고 있던 노드가 사라진다
  if (drag) return;
  clear(refs.head);
  // 네이티브 append()는 null을 "null" 텍스트로 넣기 때문에 helper를 쓴다
  // 저장 경로는 시퀀스 카드의 note에 이미 있다. 머리말에 한 번 더 넣으면
  // 줄이 넘쳐서 툴바가 두 줄로 깨진다.
  append(refs.head, [
    h('h1.screen-title', 'Task Builder — 스킬 조합'),
    dirty ? badge('저장 안 됨', 'warn') : null,
    h('span.spacer'),
    h('input.task-name.mono', {
      value: taskName,
      title: '시퀀스 이름',
      onchange: (e) => { taskName = e.target.value.trim() || 'task'; dirty = true; paint(); },
    }),
    h('button.btn', { onclick: save, disabled: !steps.length }, '저장'),
    h('button.btn.teal', { onclick: run, disabled: !steps.length || state.snapshot?.process?.robot?.running },
      '▶ 실행'),
  ]);

  clear(refs.body);
  refs.body.appendChild(h('div.cols-3', palette(), sequence(), params()));
}

async function load() {
  try {
    skills = (await api.get('/api/skills/canonical')).skills || [];
  } catch { skills = []; }
  // 저장된 적 없는 이름이면 GET이 404가 되므로, 목록으로 존재 여부를 먼저 확인한다
  try {
    const saved = (await api.get('/api/task', { quiet: true })).tasks || [];
    if (saved.some((t) => t.name === taskName)) {
      const doc = await api.get(`/api/task/${encodeURIComponent(taskName)}`, { quiet: true });
      steps = doc.steps || [];
    } else {
      steps = [];
    }
    dirty = false;
  } catch { steps = []; }

  // Task Writer에서 "Task Builder에 추가"로 넘어온 스킬
  const pending = localStorage.getItem('ditto.builderAdd');
  if (pending) {
    localStorage.removeItem('ditto.builderAdd');
    const skill = skills.find((s) => s.skill_id === pending);
    if (skill) {
      steps.push({ kind: 'skill', skill_id: skill.skill_id, task: skill.task, tool: skill.tool,
                   time_scale: 3.0, target_mode: skill.target_mode, label: skill.skill_id });
      selectedIndex = steps.length - 1;
      dirty = true;
      toast(`${pending}을(를) 시퀀스에 추가했습니다.`, 'ok');
    }
  }
  paint();
}

export default {
  title: 'Task Builder',
  mount(root) {
    refs.root = h('div.screen');
    refs.head = h('div.screen-head');
    refs.body = h('div');
    refs.root.append(refs.head, refs.body);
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
