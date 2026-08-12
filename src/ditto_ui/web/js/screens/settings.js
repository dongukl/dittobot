// 설정 - 로케일 / ROS 환경 / 로봇 / 경로 / 음성 / 진단
// ROS·로봇 값은 .runtime/ui_config.json에 저장되고, 다음에 띄우는 프로세스부터 적용된다.

import { api, toast } from '../api.js';
import { append, badge, card, clear, h } from '../dom.js';

const SECTIONS = [
  { id: 'locale',  title: '로케일 / Locale' },
  { id: 'ros',     title: 'ROS 환경 / ROS env' },
  { id: 'robot',   title: '로봇 설정 / Robot' },
  { id: 'motion',  title: '모션 튜닝 / Motion' },
  { id: 'paths',   title: '경로 / Paths' },
  { id: 'voice',   title: '음성 / Voice' },
  { id: 'diag',    title: '진단 / Diagnostics' },
];

// 모션 튜닝 필드. [라벨, 설정키, 입력타입, 도움말]
// 백엔드(ros_env._TUNING_RANGES)가 같은 범위를 다시 검증하므로, 여기 min/max는
// 편의용이다 - 브라우저를 우회해도 저장은 막힌다.
const MOTION_FIELDS = [
  ['직선 속도', 'vel_mm_s', { min: 1, max: 250, step: 5 }, 'mm/s · 스킬 재생 movel 속도'],
  ['직선 가속도', 'acc_mm_s2', { min: 1, max: 250, step: 5 }, 'mm/s²'],
  ['관절 속도', 'joint_vel_deg_s', { min: 1, max: 90, step: 1 }, 'deg/s · movej (홈 복귀 등)'],
  ['관절 가속도', 'joint_acc_deg_s2', { min: 1, max: 90, step: 1 }, 'deg/s²'],
  ['파지 Z 오프셋', 'z_grasp_offset_mm', { min: -100, max: 50, step: 1 },
    'mm · 도구 표면에서 얼마나 더 내려가 쥘지 (음수 = 아래로)'],
  ['쥠 판정 임계', 'grasp_pinch_threshold_m', { min: 0.01, max: 0.3, step: 0.01 },
    'm · 시연 녹화 시 엄지-검지 거리. 손잡이가 굵으면 키우세요'],
  ['놓음 판정 임계', 'release_pinch_threshold_m', { min: 0.01, max: 0.4, step: 0.01 },
    'm · 쥠 임계보다 커야 합니다'],
];

const MOTION_KEYS = MOTION_FIELDS.map(([, key]) => key).concat('normalize_tool_orientation');

const LOCALE_DEFAULT = { language: '한국어', unit: 'METER', dateFormat: 'YYYY-MM-DD', clock: '24시간' };

let active = 'locale';
let config = null;
let paths = null;
let diag = null;
let draft = {};
const refs = {};

function locale() {
  const saved = { ...LOCALE_DEFAULT, ...JSON.parse(localStorage.getItem('ditto.locale') || '{}') };
  const rows = [
    ['언어 / Language', 'language', ['한국어', 'English']],
    ['단위 / Unit', 'unit', ['METER', 'MILLIMETER']],
    ['날짜 형식', 'dateFormat', ['YYYY-MM-DD', 'MM/DD/YYYY']],
    ['시간', 'clock', ['24시간', '12시간']],
  ];
  return {
    body: h('div', ...rows.map(([label, key, options]) =>
      h('div.field',
        h('label', label),
        h('select', { onchange: (e) => { draft[key] = e.target.value; } },
          ...options.map((o) => h('option', { value: o, selected: (draft[key] ?? saved[key]) === o }, o)))))),
    save: () => {
      localStorage.setItem('ditto.locale', JSON.stringify({ ...saved, ...draft }));
      toast('로케일을 저장했습니다.', 'ok');
    },
  };
}

function configForm(fields) {
  const cfg = config?.config || {};
  return {
    body: h('div', ...fields.map(([label, key, type]) =>
      h('div.field',
        h('label', `${label}  ·  ${key}`),
        h('input', {
          value: draft[key] ?? cfg[key] ?? '',
          type: type === 'number' ? 'number' : 'text',
          oninput: (e) => {
            draft[key] = type === 'number' ? Number(e.target.value) : e.target.value;
          },
        })))),
    save: async () => {
      if (!Object.keys(draft).length) { toast('변경된 항목이 없습니다.'); return; }
      const res = await api.put('/api/system/config', { values: draft });
      config = { ...config, config: res.config };
      draft = {};
      toast(res.note, 'ok', '설정 저장됨');
      paint();
    },
  };
}

function motionPanel() {
  const cfg = config?.config || {};
  const defaults = config?.defaults || {};
  const val = (key) => draft[key] ?? cfg[key] ?? defaults[key];

  // 놓음 임계가 쥠 임계보다 작으면 release 판정이 영영 안 나서 녹화가 스스로
  // 끝나지 않는다. 백엔드는 각 값의 범위만 보므로 이 관계는 여기서 잡는다.
  const warning = h('div.hint', { style: { color: 'var(--danger, #d33)' } });
  const syncWarning = () => {
    const bad = Number(val('release_pinch_threshold_m')) <= Number(val('grasp_pinch_threshold_m'));
    warning.textContent = bad
      ? '⚠ 놓음 임계가 쥠 임계보다 작거나 같습니다. 이러면 시연 녹화가 스스로 끝나지 않습니다.'
      : '';
  };

  // 입력 중에는 paint()를 부르지 않는다 - 패널을 통째로 다시 그리면 타이핑
  // 도중 포커스와 커서 위치가 날아간다. 갱신이 필요한 건 경고문뿐이다.
  const field = ([label, key, attrs, hint]) => h('div.field',
    h('label', `${label}  ·  ${key}`),
    h('input', {
      type: 'number', value: val(key), ...attrs,
      oninput: (e) => { draft[key] = Number(e.target.value); syncWarning(); },
    }),
    h('div.hint', `${hint}  ·  기본값 ${defaults[key]}`));

  const body = h('div',
    h('div.hint', { style: { marginBottom: '14px' } },
      '저장하면 .runtime/ui_config.json에 기록되고, 다음에 띄우는 노드부터 적용됩니다. '
      + '실행 중인 프로세스에는 반영되지 않습니다 — 정지 후 다시 시작하세요.'),
    ...MOTION_FIELDS.map(field),
    warning,
    h('div.field',
      h('label', '도구 자세 정규화  ·  normalize_tool_orientation'),
      h('select', {
        onchange: (e) => { draft.normalize_tool_orientation = Number(e.target.value); },
      },
        ...[[1, '켬 (시연 방향으로 세워서 실행)'], [0, '끔 (잡은 그대로 실행)']].map(([v, t]) =>
          h('option', { value: v, selected: Number(val('normalize_tool_orientation')) === v }, t))),
      h('div.hint',
        '스킬 궤적은 시연 당시 도구 방향 기준입니다. 켜두면 잡아 올린 뒤 손목을 돌려 '
        + '그 방향으로 되돌린 뒤 실행합니다.')),
    h('div', { style: { marginTop: '18px' } },
      h('button.btn.sm', {
        onclick: async () => {
          const res = await api.post('/api/system/config/reset',
            { values: Object.fromEntries(MOTION_KEYS.map((k) => [k, null])) });
          config = { ...config, config: res.config };
          draft = {};
          toast(res.note, 'ok', '모션 튜닝');
          paint();
        },
      }, '모션 튜닝만 기본값으로')));
  syncWarning();

  return {
    body,
    save: async () => {
      const values = Object.fromEntries(
        Object.entries(draft).filter(([k]) => MOTION_KEYS.includes(k)));
      if (!Object.keys(values).length) { toast('변경된 항목이 없습니다.'); return; }
      const res = await api.put('/api/system/config', { values });
      config = { ...config, config: res.config };
      draft = {};
      toast(res.note, 'ok', '모션 튜닝 저장됨');
      paint();
    },
  };
}

function pathsPanel() {
  return {
    body: paths
      ? h('div.list', ...paths.paths.map((p) => h('div.row',
          h('div.row-main', h('div.row-title', p.key), h('div.row-sub', p.path)),
          badge(p.exists ? '있음' : '없음', p.exists ? 'pass' : 'fail'))))
      : h('div.empty', '경로를 불러오는 중…'),
    readOnly: true,
  };
}

function diagPanel() {
  if (!diag) {
    return { body: h('div.empty', '진단을 실행하려면 아래 버튼을 누르세요.'), readOnly: true };
  }
  return {
    body: h('div',
      h('div.list', ...diag.checks.map((c) => h('div.row',
        h('div.row-main', h('div.row-title', c.name), h('div.row-sub', c.detail)),
        badge(c.ok ? 'OK' : '확인 필요', c.ok ? 'pass' : 'warn')))),
      h('h4', { style: { margin: '16px 0 8px', fontSize: '14px' } }, `ROS2 노드 ${diag.nodes.length}개`),
      diag.nodes.length
        ? h('div.log', { style: { maxHeight: '200px' } }, diag.nodes.join('\n'))
        : h('div.hint', '노드가 보이지 않습니다. 브링업(dsr_bringup2)이 떠 있는지, ROS_DOMAIN_ID가 맞는지 확인하세요.')),
    readOnly: true,
  };
}

function panelFor(id) {
  if (id === 'locale') return locale();
  if (id === 'ros') {
    return configForm([
      ['ROS 배포판', 'ros_distro'],
      ['cobot_ws 경로 (DSR_ROBOT2)', 'cobot_ws'],
      ['ROS_DOMAIN_ID', 'ros_domain_id', 'number'],
      ['ROS_LOCALHOST_ONLY', 'ros_localhost_only', 'number'],
      ['RMW_IMPLEMENTATION', 'rmw_implementation'],
      ['네트워크 인터페이스 (CycloneDDS)', 'network_interface'],
    ]);
  }
  if (id === 'robot') {
    return configForm([
      ['로봇 ID (namespace)', 'robot_id'],
      ['모델', 'robot_model'],
      ['모드', 'robot_mode'],
      ['호스트', 'robot_host'],
      ['포트', 'robot_port', 'number'],
      ['그리퍼 모델 (rg2/rg6)', 'gripper_model'],
      ['그리퍼 호스트 (Compute Box)', 'gripper_host'],
      ['그리퍼 포트 (Modbus TCP)', 'gripper_port', 'number'],
      ['조그 서버 URL', 'jog_server_url'],
      ['기본 time-scale', 'default_time_scale', 'number'],
    ]);
  }
  if (id === 'motion') return motionPanel();
  if (id === 'paths') return pathsPanel();
  if (id === 'voice') return configForm([['웨이크워드', 'wakeword']]);
  return diagPanel();
}

function paint() {
  if (!refs.root) return;
  clear(refs.nav);
  for (const section of SECTIONS) {
    refs.nav.appendChild(h('button.row' + (active === section.id ? '.is-active' : ''), {
      style: active === section.id
        ? { background: 'var(--primary)', color: '#fff', borderColor: 'var(--primary)' }
        : {},
      onclick: () => { active = section.id; draft = {}; paint(); },
    }, h('div.row-main', h('div.row-title', section.title))));
  }

  const panel = panelFor(active);
  clear(refs.panel);
  append(refs.panel, [
    h('div.card-head', h('h3.card-title', SECTIONS.find((s) => s.id === active).title), h('span.spacer'),
      active === 'diag'
        ? h('button.btn.sm.primary', {
            onclick: async () => { diag = await api.get('/api/system/diagnostics'); paint(); },
          }, '진단 실행')
        : null),
    panel.body,
    panel.readOnly ? null : h('div.modal-actions', { style: { marginTop: '18px' } },
      h('button.btn', { onclick: () => { draft = {}; paint(); } }, '취소'),
      h('button.btn.primary', { onclick: panel.save }, '확인')),
  ]);
}

async function load() {
  try { config = await api.get('/api/system/config'); } catch { config = null; }
  try { paths = await api.get('/api/system/paths'); } catch { paths = null; }
  paint();
}

export default {
  title: '설정',
  mount(root) {
    refs.root = h('div.screen');
    refs.nav = h('div.list');
    refs.panel = h('section.card', { style: { minHeight: '520px' } });
    refs.root.append(
      h('div.screen-head',
        h('h1.screen-title', '설정'),
        h('span.screen-sub', 'ROS 환경 · 로봇 · 모션 튜닝 · 경로 · 음성'),
        h('span.spacer'),
        badge('.runtime/ui_config.json', 'info')),
      h('div', { style: { display: 'grid', gridTemplateColumns: '300px minmax(0, 1fr)', gap: '14px', alignItems: 'start' } },
        card(null, {}, refs.nav),
        refs.panel));
    root.appendChild(refs.root);
    paint();
    load();
  },
  unmount() { refs.root = null; },
};
