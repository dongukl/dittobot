// Workcell Manager - 로봇 / 엔드이펙터 / 작업기계 / 주변장치 4섹션.
// 펜던트의 "+ 추가" 구조를 유지하되, 실제 구성은 ditto_system 소스와 resource/에서 읽는다.

import { api, infoModal, toast } from '../api.js';
import { badge, clear, fmt, h, kv } from '../dom.js';

let data = null;
const refs = {};

// Bento 배치: 항목이 8개인 로봇을 크게, 나머지를 작게 둔다. 같은 크기로 4등분하면
// 정보량이 3배 차이나는 칸들이 같은 무게로 보인다.
// dot 색은 Home 타일과 같은 값을 쓴다 (같은 대상 = 같은 색).
const SECTIONS = [
  { key: 'robot',        title: '로봇 / Robot',            dot: 'var(--primary)', span: 'bento-span-6 bento-row-span-2' },
  { key: 'end_effector', title: '엔드이펙터 / End effector', dot: 'var(--teal)',    span: 'bento-span-3' },
  { key: 'tools',        title: '작업기계 / Tools',         dot: 'var(--amber)',   span: 'bento-span-3' },
  { key: 'peripherals',  title: '주변장치 / Peripherals',   dot: 'var(--slate)',   span: 'bento-span-6' },
];

function sectionSummary(key) {
  const d = data[key].detail;
  if (key === 'robot') return `${d.config.robot_id} · ${d.config.robot_model} · ${d.config.robot_host}:${d.config.robot_port}`;
  if (key === 'end_effector') return `${d.name} · TCP z ${d.tcp_z_mm} mm · 개폐 0–${d.width_mm.max} mm`;
  if (key === 'tools') return d.tools.map((t) => t.id).join(' · ');
  return `RealSense D435 · wakeword ${d.mic.wakeword} · 음성 ${d.mic.running ? 'ON' : 'OFF'}`;
}

function detailBody(sectionKey, itemId) {
  const d = data[sectionKey].detail;

  if (sectionKey === 'robot') {
    if (itemId === 'Robot Limits') {
      return h('table.table',
        h('tr', h('th', 'JOINT'), h('th', 'minimum'), h('th', 'maximum')),
        ...d.limits.map((l, i) =>
          h('tr', h('td', `joint_${i + 1}`), h('td', `${l.minimum}°`), h('td', `${l.maximum}°`))));
    }
    if (itemId === 'World Coordinates') {
      const m = d.handeye.matrix;
      if (!m) return h('div.hint.danger', d.handeye.error || '핸드아이 파일이 없습니다.');
      return h('div',
        h('table.table', ...m.map((row) => h('tr', ...row.map((v) => h('td', fmt.num(v, 5)))))),
        h('p.card-note', { style: { marginTop: '10px' } },
          `translation ≈ [${d.handeye.translation_mm.join(', ')}] mm · ${d.handeye.path}`));
    }
    if (itemId === 'System Variable') {
      return kv([
        ['default time_scale', d.config.default_time_scale],
        ['wakeword', d.config.wakeword],
        ...Object.entries(d.env_keys).map(([k, v]) => [k, v ? '설정됨' : '없음']),
      ]);
    }
    if (itemId === 'Safety Stop Modes') {
      return h('div',
        h('p', 'STOP 버튼과 프로세스 정지는 다음 순서로 신호를 보냅니다.'),
        kv([['1단계', 'SIGINT (노드가 그리퍼/카메라 정리)'],
            ['2단계', 'SIGTERM (5초 후)'],
            ['3단계', 'SIGKILL (다시 5초 후)']]),
        h('div.hint.danger', { style: { marginTop: '12px' } },
          '이 경로는 소프트웨어 정지입니다. 즉시 정지가 필요하면 물리 비상정지 버튼을 사용하세요.'));
    }
    if (itemId === 'Nudge') {
      location.hash = '#/jog';
      return null;
    }
    if (itemId === 'Normal I/O' || itemId === 'Safety I/O') {
      return h('div.hint.info',
        'ditto_system은 I/O를 직접 다루지 않습니다. 값 확인은 두산 펜던트/Dart-Platform에서 하세요.');
    }
    return kv(Object.entries(d.config));
  }

  if (sectionKey === 'end_effector') {
    return kv([
      ['이름', d.name],
      ['드라이버', d.driver],
      ['TCP z', `${d.tcp_z_mm} mm`],
      ['개폐 폭', `${d.width_mm.min} … ${d.width_mm.max} mm`],
      ['드라이버 파일', d.available ? '확인됨' : '없음'],
    ]);
  }

  if (sectionKey === 'tools') {
    const tool = d.tools.find((t) => t.id === itemId);
    if (!tool) return kv([['등록된 task', d.tasks.join(', ')]]);
    return h('div',
      kv([['검출 프롬프트', tool.prompts.join(' / ')],
          ['음성 별칭', tool.aliases.length ? tool.aliases.join(', ') : '—']]),
      h('div.hint.info', { style: { marginTop: '12px' } },
        'open-vocabulary 검출이라 목록에 없는 도구도 이름 그대로 프롬프트로 쓸 수 있습니다. ' +
        '목록을 바꾸려면 ditto_system/tasks.py의 TOOL_PROMPTS를 수정하세요.'));
  }

  if (itemId.startsWith('마이크')) {
    return h('div',
      kv([['웨이크워드', d.mic.wakeword], ['상태', d.mic.running ? '실행 중' : '정지']]),
      h('div.btn-row', { style: { marginTop: '12px' } },
        h('button.btn.sm.primary', {
          onclick: async () => { await api.post('/api/system/voice/start'); toast('음성 노드를 켰습니다.', 'ok'); load(); },
        }, 'get_keyword 시작'),
        h('button.btn.sm', {
          onclick: async () => { await api.post('/api/system/voice/stop'); toast('음성 노드를 껐습니다.', 'ok'); load(); },
        }, '정지')));
  }
  if (itemId === 'MobileSAM') {
    return kv([['경로', d.mobile_sam.path], ['존재', d.mobile_sam.exists ? '있음' : '없음']]);
  }
  return kv(Object.entries(d.camera));
}

function widget(section) {
  const block = data[section.key];

  const items = block.items.map((item) => h('button.wc-item', {
    onclick: () => {
      const content = detailBody(section.key, item.id);
      if (content) infoModal(item.id, content, section.title);
    },
  },
    h('div.wc-item-main',
      h('div.wc-item-title', item.id),
      h('div.wc-item-sub', item.summary)),
    h('span.wc-item-chevron', '›')));

  const add = h('button.wc-add', {
    onclick: () => infoModal('항목 추가',
      h('div',
        h('p', '구성 항목은 ditto_system 소스와 resource/에서 읽어옵니다. UI에서 새로 만들지 않습니다.'),
        kv([['도구 추가', 'ditto_system/tasks.py · TOOL_PROMPTS'],
            ['리밋 변경', 'ditto_system/jog_server.py · JOINT_LIMITS_DEG'],
            ['핸드아이', 'resource/T_gripper2camera.npy (handeye.py로 재계산)'],
            ['로봇 접속', '설정 화면 · ROS 환경 / 로봇']])),
      section.title),
  }, '＋ 항목 추가');

  const el = h('section.wc-widget',
    h('div.wc-widget-head',
      h('i.dot', { style: { background: section.dot } }),
      h('h3.wc-widget-title', section.title),
      h('span.spacer'),
      h('span.wc-count', `${block.count}`)),
    h('div.wc-widget-summary', sectionSummary(section.key)),
    h('div.wc-list', ...items, add));

  el.className = 'wc-widget ' + section.span;
  return el;
}

function paint() {
  if (!refs.root) return;
  clear(refs.body);
  if (!data) {
    refs.body.appendChild(h('div.empty', '워크셀 구성을 불러오는 중…'));
    return;
  }
  refs.body.appendChild(h('div.bento-grid', ...SECTIONS.map(widget)));
}

async function load() {
  try {
    data = await api.get('/api/workcell');
  } catch { data = null; }
  paint();
}

export default {
  title: 'Workcell Manager',
  mount(root) {
    refs.root = h('div.screen');
    refs.body = h('div');
    refs.root.append(
      h('div.screen-head',
        h('h1.screen-title', 'Workcell Manager'),
        h('span.screen-sub', '로봇 · 엔드이펙터 · 작업기계 · 주변장치'),
        h('span.spacer'),
        badge('읽기 전용 구성', 'info')),
      refs.body);
    root.appendChild(refs.root);
    paint();
    load();
  },
  unmount() { refs.root = null; },
};
