// Task Writer - 사람 시연 -> 스킬 파이프라인 (실행명령어.txt PIPELINE A)
//   ① 녹화 record_trajectory  ② 스무딩 smooth  ③ 검증 verify
//   ④ 재현 dense_replay(dry-run 선행)  ⑤ 스킬화 segment_trajectory

import { api, modal, toast } from '../api.js';
import { refresh, state, subscribe } from '../bus.js';
import { badge, blob, card, clear, fmt, h, stat } from '../dom.js';

const STEPS = [
  { id: 1, title: '녹화 Record', exe: 'record_trajectory' },
  { id: 2, title: '스무딩 Smooth', exe: 'smooth_trajectory' },
  { id: 3, title: '검증 Verify', exe: 'verify_trajectory' },
  { id: 4, title: '재현 Replay', exe: 'dense_replay --dry-run' },
  { id: 5, title: '스킬화 Skill', exe: 'segment_trajectory' },
];

let unsub = null;
let active = 1;
let files = null;         // /api/skills 응답
let results = {};         // step -> 실행 결과
let recordForm = { name: '', task: 'Hammering', tool: 'hammer', target: 'wall', no_robot: false };
let picks = { smooth: '', verify: '', replay: '', segment: '' };
let replayOpts = { time_scale: 3.0, fixed_orientation: false, no_pick: false };
let lastSkill = null;
let busy = null;          // 실행 중인 스텝 { step, hint }
const refs = {};

// --- 공통 ---
function stageFiles(stage, ext = '.json') {
  return (files?.[stage] || []).filter((f) => f.filename.endsWith(ext));
}

function fileSelect(stage, key, ext = '.json') {
  const list = stageFiles(stage, ext);
  if (!picks[key] && list.length) picks[key] = list[0].path;
  return h('select', {
    onchange: (e) => { picks[key] = e.target.value; },
    style: { minHeight: '46px', width: '100%', fontFamily: 'var(--mono)', borderRadius: '8px',
             border: '1px solid var(--line-strong)', padding: '0 10px' },
  }, ...(list.length
    ? list.map((f) => h('option', { value: f.path, selected: f.path === picks[key] }, f.filename))
    : [h('option', { value: '' }, `${stage}/ 에 파일이 없습니다`)]));
}

function verdictBadge(result) {
  if (!result) return badge('대기', '');
  return badge(result.verdict === 'PASS' ? 'PASS' : 'FAIL', result.verdict === 'PASS' ? 'pass' : 'fail');
}

function resultPanel(step) {
  const result = results[step];
  if (!result) return null;
  const parsed = result.parsed || {};
  return h('div', { style: { marginTop: '14px' } },
    h('div.stat-grid',
      stat('exit code', String(result.exit_code)),
      stat('소요', `${result.duration_sec}s`),
      parsed.rmse_mm !== undefined ? stat('position RMSE', `${parsed.rmse_mm} mm`) : null,
      parsed.max_error_mm !== undefined ? stat('max error', `${parsed.max_error_mm} mm`) : null,
      parsed.reversal_original !== undefined
        ? stat('reversal 보존', `${parsed.reversal_original} → ${parsed.reversal_reconstructed}`) : null,
      parsed.segments !== undefined ? stat('segments', String(parsed.segments)) : null),
    result.outputs?.length
      ? h('div', { style: { marginTop: '10px' } },
          h('div.card-note', '산출물'),
          h('div.list', ...result.outputs.map((p) => h('div.row',
            h('div.row-main', h('div.row-sub', p)),
            p.endsWith('.png')
              ? h('button.btn.sm', { onclick: () => showImage(p) }, '보기')
              : null))))
      : null,
    h('div.log', { style: { marginTop: '10px', maxHeight: '220px' } },
      (result.stdout || '') + (result.stderr ? '\n[stderr]\n' + result.stderr : '')));
}

function showImage(relPath) {
  const parts = relPath.split('/');
  const url = `/api/skills/${parts[parts.length - 2]}/${parts[parts.length - 1]}`;
  modal({
    title: fmt.base(relPath),
    body: h('img', { src: url, style: { width: '100%', borderRadius: '8px' } }),
    confirmText: '닫기', cancelText: '취소',
  });
}

async function runStep(step, endpoint, payload, { timeoutHint = '' } = {}) {
  // 버튼 글자만 '실행 중…'으로 바꾸면 몇 분짜리 단계에서 멈춘 것처럼 보인다.
  // 패널을 블롭 대기 화면으로 바꿔 '학습하고 있다'를 계속 말해준다.
  busy = { step, hint: timeoutHint };
  paint();
  try {
    results[step] = await api.post(endpoint, payload);
    const ok = results[step].verdict === 'PASS';
    toast(`${STEPS[step - 1].title} ${ok ? '완료' : '실패'}`, ok ? 'ok' : 'error');
    await loadFiles();
  } catch {
    // 토스트는 api.js가 띄운다
  } finally {
    busy = null;
    paint();
  }
}

// --- 스텝별 패널 ---
function panelRecord() {
  const proc = state.snapshot?.process?.robot;
  const recording = proc?.running && proc.exe === 'record_trajectory';
  const frame = state.snapshot?.frame?.coords;

  const input = (key, label, placeholder = '') => h('div.field',
    h('label', label),
    h('input', {
      value: recordForm[key], placeholder, disabled: recording,
      oninput: (e) => { recordForm[key] = e.target.value; },
    }));

  return h('div',
    h('p.card-note', { style: { marginBottom: '14px' } },
      '도구를 카메라에 보여주고 엄지+검지로 잡으면 기록이 시작됩니다. 손을 펴면 종료 + 품질 검사 + 자동 스무딩까지 진행됩니다. ' +
      '입력값 4가지는 노드가 시작 직후 stdin으로 묻는 항목이라 여기서 미리 채워 보냅니다.'),
    h('div.field-row',
      input('name', '파일명', 'hammering_wall_01'),
      input('task', 'Task', 'Hammering / Brushing / Bring / Tightening / Loosening'),
      input('tool', 'Tool', 'hammer / brush'),
      input('target', 'Target', 'wall / table / human')),
    h('label.check', { style: { marginBottom: '14px' } },
      h('input', { type: 'checkbox', checked: recordForm.no_robot, disabled: recording,
        onchange: (e) => { recordForm.no_robot = e.target.checked; } }),
      '--no-robot (로봇 없이 카메라만 테스트)'),
    h('div.btn-row',
      recording
        ? h('button.btn.danger', {
            onclick: async () => { await api.post('/api/pipeline/record', { action: 'stop' }); toast('녹화를 정지했습니다.', 'ok'); refresh(); },
          }, '녹화 정지 (SIGINT)')
        : h('button.btn.primary', {
            disabled: !recordForm.name || !recordForm.task || !recordForm.tool,
            onclick: async () => {
              await api.post('/api/pipeline/record', { action: 'start', ...recordForm });
              toast('record_trajectory를 시작했습니다. OpenCV 창을 확인하세요.', 'ok');
              refresh();
            },
          }, '녹화 시작'),
      recording || (recordForm.name && recordForm.task && recordForm.tool)
        ? null
        : h('span.card-note', { style: { alignSelf: 'center' } },
            '파일명 / Task / Tool을 모두 채워야 시작할 수 있습니다.')),
    h('div.frame-box', { style: { marginTop: '14px' } }, framePreview(frame, recording)));
}

// coords_frame.jpg는 지난 녹화 파일이 그대로 남아 있다. exists만 보면 3일 전 프레임을
// '지금 카메라 화면'처럼 보여주게 된다. 신선한 것만 사진으로 취급한다.
const FRAME_FRESH_SEC = 5;

function framePreview(frame, recording) {
  const fresh = frame?.exists && frame.age_sec != null && frame.age_sec < FRAME_FRESH_SEC;
  if (fresh) {
    return h('img', { src: `/api/status/frame.jpg?kind=coords&t=${Math.floor(Date.now() / 500)}` });
  }
  if (recording) {
    // 녹화는 시작됐는데 새 프레임이 아직 안 떨어진 구간. 빈 상자면 고장처럼 보인다.
    return blob('시연을 지켜보는 중', '도구를 잡으면 기록이 시작됩니다');
  }
  return h('div',
    h('div', '녹화를 시작하면 좌표 오버레이 프레임이 여기에 표시됩니다.'),
    frame?.exists
      ? h('div.card-note', { style: { marginTop: '6px' } },
          `마지막 프레임 ${fmt.elapsed(frame.age_sec)} 전`)
      : null);
}

function panelSimple(step, stage, endpoint, description) {
  return h('div',
    h('p.card-note', { style: { marginBottom: '14px' } }, description),
    h('div.field', h('label', `입력 파일 (skills/${stage}/)`), fileSelect(stage, endpoint.split('/').pop())),
    h('div.btn-row',
      h('button.btn.primary', {
        dataset: { run: '1' },
        onclick: () => runStep(step, `/api/pipeline/${endpoint.split('/').pop()}`, { input_path: picks[endpoint.split('/').pop()] }),
      }, '실행')),
    resultPanel(step));
}

function panelReplay() {
  const dryOk = results[4]?.verdict === 'PASS';
  const proc = state.snapshot?.process?.robot;
  const replaying = proc?.running && proc.exe === 'dense_replay';

  return h('div',
    h('p.card-note', { style: { marginBottom: '14px' } },
      '사람 시연을 로봇이 그대로 따라가는지 확인하는 단계입니다. dry-run이 통과해야 실물 실행 버튼이 열립니다.'),
    h('div.field', h('label', '입력 파일 (skills/smooth/)'), fileSelect('smooth', 'replay')),
    h('div.field',
      h('label', 'time-scale (사람 대비 감속 배율 · 클수록 느림)'),
      h('div.segmented', ...[1.0, 2.0, 3.0, 5.0].map((v) =>
        h('button', { class: replayOpts.time_scale === v ? 'is-active' : '',
          onclick: () => { replayOpts.time_scale = v; paint(); } }, v.toFixed(1))))),
    h('label.check',
      h('input', { type: 'checkbox', checked: replayOpts.fixed_orientation,
        onchange: (e) => { replayOpts.fixed_orientation = e.target.checked; } }),
      '--fixed-orientation (자세 없이 위치만 재현)'),
    h('label.check', { style: { marginTop: '8px', marginBottom: '14px' } },
      h('input', { type: 'checkbox', checked: replayOpts.no_pick,
        onchange: (e) => { replayOpts.no_pick = e.target.checked; } }),
      '--no-pick (도구 파지 생략)'),
    h('div.btn-row',
      h('button.btn.primary', {
        dataset: { run: '1' },
        onclick: () => runStep(4, '/api/pipeline/replay',
          { input_path: picks.replay, dry_run: true, ...replayOpts }, { timeoutHint: '최대 5분' }),
      }, 'dry-run 실행'),
      replaying
        ? h('button.btn.danger', { onclick: async () => { await api.post('/api/status/stop'); refresh(); } }, '재현 정지')
        : h('button.btn.teal', {
            disabled: !dryOk,
            onclick: async () => {
              const ok = await modal({
                title: '실물 로봇에서 재현합니다',
                sub: `${fmt.base(picks.replay)} · time-scale ${replayOpts.time_scale}`,
                body: h('div.hint.danger',
                  '홈 → 도구 파지 → 궤적 실행 → 반납 → 홈 순으로 실제 로봇이 움직입니다. ' +
                  '작업 반경 확인 후 진행하세요. (터미널의 yes 확인 절차를 이 창이 대신합니다)'),
                confirmText: '실행', danger: true,
              });
              if (!ok) return;
              await api.post('/api/pipeline/replay',
                { input_path: picks.replay, dry_run: false, confirm: true, ...replayOpts });
              toast('dense_replay를 시작했습니다.', 'ok');
              refresh();
            },
          }, dryOk ? '실물 실행' : 'dry-run 통과 후 활성화')),
    resultPanel(4));
}

function panelSegment() {
  return h('div',
    h('p.card-note', { style: { marginBottom: '14px' } },
      '세그먼트를 movel/movec 프리미티브로 맞추고 fidelity를 검사해 canonical 스킬로 저장합니다. ' +
      'SKILL_FIDELITY_FAILED가 뜨면 스킬이 저장되지 않습니다.'),
    h('div.field', h('label', '입력 파일 (skills/smooth/)'), fileSelect('smooth', 'segment')),
    h('div.btn-row',
      h('button.btn.primary', {
        dataset: { run: '1' },
        onclick: async () => {
          await runStep(5, '/api/pipeline/segment', { input_path: picks.segment });
          await loadSkill();
        },
      }, '스킬화 실행')),
    resultPanel(5),
    lastSkill ? skillSummary(lastSkill) : null);
}

function skillSummary(skill) {
  const f = skill.fidelity;
  return h('div', { style: { marginTop: '16px' } },
    h('div.spread', { style: { marginBottom: '10px' } },
      h('h4', { style: { margin: 0 } }, skill.skill_id),
      f.pass ? badge('FIDELITY PASS', 'pass') : badge('FIDELITY FAIL', 'fail'),
      h('span.spacer'),
      h('button.btn.sm.outline', {
        onclick: () => {
          localStorage.setItem('ditto.builderAdd', skill.skill_id);
          location.hash = '#/builder';
        },
      }, 'Task Builder에 추가')),
    h('div.stat-grid',
      stat('position RMSE', `${fmt.num(f.position_rmse_mm)} mm`),
      stat('max error', `${fmt.num(f.max_position_error_mm)} mm`),
      stat('path length ratio', fmt.num(f.path_length_ratio, 4)),
      stat('reversal 보존', `${f.reversals_original} → ${f.reversals_reconstructed}`)),
    h('div.table-wrap', { style: { marginTop: '10px' } },
      h('table.table',
        h('tr', h('th', '#'), h('th', 'label'), h('th', 'type'), h('th', 'sec'), h('th', 'path (mm)'), h('th', 'fit err')),
        ...skill.segments.map((s) => h('tr',
          h('td', String(s.index).padStart(3, '0')),
          h('td', { class: s.label === 'strike' ? 'em' : '' }, s.label || '—'),
          h('td', s.type || '—'),
          h('td', fmt.num(s.duration_sec)),
          h('td', fmt.num(s.path_length_mm, 1)),
          h('td', fmt.num(s.fit_error_mm, 2)))))));
}

// --- 조립 ---
function stepsBar() {
  return h('div.steps', ...STEPS.map((s) => {
    const result = results[s.id];
    const done = result?.verdict === 'PASS';
    const failed = result && result.verdict !== 'PASS';
    return h('button.step' + (active === s.id ? '.is-active' : '') + (result ? '' : '.is-pending'), {
      onclick: () => { active = s.id; paint(); },
    },
      h('div.step-head', h('span.step-num', String(s.id)), h('span.step-title', s.title)),
      h('span.step-exe', s.exe),
      h('span.step-state' + (failed ? '.fail' : done ? '' : '.idle'),
        s.id === 1
          ? (state.snapshot?.process?.robot?.exe === 'record_trajectory' ? '녹화 중' : '대기')
          : done ? (s.id === 5 ? 'FIDELITY PASS' : 'PASS') : failed ? 'FAIL' : '대기'));
  }));
}

function artifactsCard() {
  const stages = ['raw', 'smooth', 'verify', 'classify', 'canonical'];
  const rows = [];
  for (const stage of stages) {
    for (const f of (files?.[stage] || []).slice(0, 4)) {
      rows.push(h('div.row',
        h('div.row-main', h('div.row-sub', `${stage}/${f.filename}`)),
        f.kind === 'image'
          ? h('button.btn.sm', { onclick: () => showImage(`${stage}/${f.filename}`) }, '보기')
          : badge(String(f.trajectory_count ?? f.poses_count ?? f.frames_count ?? f.segments_count ?? ''), '')));
    }
  }
  return card('산출물 / Artifacts', { note: 'skills/ 최신 항목' },
    rows.length ? h('div.list', ...rows) : h('div.empty', '아직 산출물이 없습니다.'));
}

function logCard() {
  const proc = state.snapshot?.process?.robot || {};
  return h('section.card',
    h('div.log-head', h('span', 'process log tail'), h('span.spacer'),
      proc.running ? badge(proc.exe, 'running') : null),
    h('div.log', (proc.log_tail || []).join('\n') || '표시할 로그가 없습니다.'));
}

function paint() {
  if (!refs.root) return;
  clear(refs.steps);
  refs.steps.appendChild(stepsBar());

  clear(refs.body);
  const step = STEPS[active - 1];
  let panel;
  if (busy) panel = blob(`${STEPS[busy.step - 1].title} 학습 중`, busy.hint || '끝나면 결과가 여기에 나옵니다');
  else if (active === 1) panel = panelRecord();
  else if (active === 2) panel = panelSimple(2, 'raw', '/api/pipeline/smooth',
    '원본 시연을 필터링해 dense 궤적을 만듭니다. 반드시 "reversal N→N"으로 방향 반전이 보존됐는지 확인하세요.');
  else if (active === 3) panel = panelSimple(3, 'smooth', '/api/pipeline/verify',
    '로봇에 보내기 전 좌표 범위와 급변 구간을 확인합니다.');
  else if (active === 4) panel = panelReplay();
  else panel = panelSegment();

  refs.body.appendChild(card(`${'①②③④⑤'[active - 1]} ${step.title}`, {
    note: step.exe,
    actions: verdictBadge(results[active]),
  }, panel));

  clear(refs.side);
  refs.side.append(artifactsCard(), logCard());
}

async function loadFiles() {
  try { files = await api.get('/api/skills'); } catch { files = null; }
}

async function loadSkill() {
  try {
    const res = await api.get('/api/skills/canonical');
    lastSkill = (res.skills || [])[0] || null;
  } catch { lastSkill = null; }
  paint();
}

export default {
  title: 'Task Writer',
  mount(root) {
    refs.root = h('div.screen');
    refs.steps = h('div');
    refs.body = h('div');
    refs.side = h('div', { style: { display: 'flex', flexDirection: 'column', gap: '14px' } });
    refs.root.append(
      h('div.screen-head',
        h('h1.screen-title', 'Task Writer — 사람 시연 → 스킬 파이프라인'),
        h('span.screen-sub', 'PIPELINE A'),
        h('span.spacer'),
        h('span.screen-sub.mono', recordForm.name || '')),
      refs.steps,
      h('div.cols-2-1', refs.body, refs.side));
    root.appendChild(refs.root);
    paint();
    loadFiles().then(() => { paint(); loadSkill(); });
    unsub = subscribe(() => paint());
  },
  unmount() {
    if (unsub) unsub();
    unsub = null;
    refs.root = null;
  },
};
