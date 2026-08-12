// 상태 - 카메라 프레임 / phase 타임라인 / 음성 / 프로세스 로그

import { api, modal, toast } from '../api.js';
import { refresh, state, subscribe } from '../bus.js';
import { badge, card, clear, fmt, h } from '../dom.js';
import { isFailure, PHASE_KO, PHASES, resolvePhase } from '../phases.js';

const VOICE_STATES = ['listening_for_wakeword', 'recording', 'processing', 'done'];

let unsub = null;
let frameKind = 'frame';
let frameTimer = null;
const refs = {};

function frameCard() {
  const info = state.snapshot?.frame?.[frameKind === 'frame' ? 'frame' : 'coords'];
  const box = h('div.frame-box');

  if (info?.exists) {
    box.appendChild(h('img', {
      src: `/api/status/frame.jpg?kind=${frameKind}&t=${Math.floor(Date.now() / 400)}`,
      alt: '카메라 프레임',
      onerror: (e) => { e.target.replaceWith(h('div', '프레임을 불러오지 못했습니다.')); },
    }));
  } else {
    box.appendChild(h('div',
      h('div', frameKind === 'frame' ? '실행 중 카메라 프레임' : '녹화 중 좌표 오버레이 프레임'),
      h('div', { style: { marginTop: '6px' } }, `/api/status/frame.jpg?kind=${frameKind}`)));
  }

  const toggle = h('div.segmented',
    ...[['frame', 'frame.jpg'], ['coords', 'coords_frame.jpg']].map(([key, label]) =>
      h('button', {
        class: frameKind === key ? 'is-active' : '',
        style: { minWidth: '130px' },
        onclick: () => { frameKind = key; paint(); },
      }, label)));

  return card('카메라 / Frame', {
    note: info?.exists ? `${fmt.num(info.age_sec, 1)}초 전` : '프레임 없음',
    actions: toggle,
  }, box);
}

function phaseCard() {
  const st = state.snapshot?.status || {};
  const ph = resolvePhase(st.phase);
  const failed = ph.cursor === PHASES.length - 1 && isFailure(st.status_text);
  return card('Phase 타임라인', {
    note: st.stale ? '갱신이 20초 이상 없음' : '',
    actions: badge(failed ? '실패' : ph.label, failed ? 'fail' : ph.moving ? 'running' : 'info'),
  },
    h('div.phases', ...PHASES.map((p, i) => {
      const here = i === ph.cursor;
      return h('div.phase'
        + (i < ph.cursor ? '.done' : '')
        + (here ? '.current' : '')
        + (here && ph.moving ? '.is-moving' : '')
        + (here && failed ? '.is-fail' : ''),
        // 상태 화면은 기술 화면이라 원문 문자열을 그대로 둔다 (Home은 한글 라벨)
        h('div.bulb'), h('span', p));
    })),
    h('div.card-note', { style: { marginTop: '12px' } }, st.status_text || '—'));
}

function voiceCard() {
  const voice = state.snapshot?.voice || {};
  const running = state.snapshot?.process?.voice?.running;
  return card('음성 / voice_status.json', {
    note: running ? 'get_keyword 실행 중' : 'get_keyword 정지',
    actions: h('div.btn-row',
      running
        ? h('button.btn.sm', { onclick: async () => { await api.post('/api/system/voice/stop'); refresh(); } }, '정지')
        : h('button.btn.sm.outline', { onclick: async () => { await api.post('/api/system/voice/start'); refresh(); } }, '시작')),
  },
    h('div.segmented', { style: { marginBottom: '12px' } },
      ...VOICE_STATES.map((s) =>
        h('button', { class: voice.state === s ? 'is-active' : '', disabled: true,
          style: { minWidth: '0', flex: '1', fontSize: '12px' } }, s))),
    h('div.stat',
      h('div.stat-label', 'transcript'),
      h('div', { style: { fontSize: '15px', marginTop: '2px' } }, voice.transcript || '—')),
    h('div.stat', { style: { marginTop: '8px' } },
      h('div.stat-label', 'intent'),
      h('div.mono', { style: { fontSize: '13px', marginTop: '2px' } },
        voice.intent ? JSON.stringify(voice.intent) : (voice.tools ? String(voice.tools) : '—'))));
}

function logCard() {
  const proc = state.snapshot?.process?.robot || {};
  const lines = proc.log_tail || [];
  const title = proc.running ? `${proc.exe} · log tail ${lines.length}` : '로봇 슬롯 로그 (마지막 실행)';

  const stopBtn = h('button.btn.sm.danger', {
    disabled: !proc.running,
    onclick: async () => {
      const ok = await modal({
        title: 'SIGINT 전송',
        sub: proc.meta?.label || proc.exe,
        body: h('div.hint.danger', '실행 중인 노드에 인터럽트를 보냅니다.'),
        confirmText: '전송', danger: true,
      });
      if (!ok) return;
      await api.post('/api/status/stop');
      toast('SIGINT를 보냈습니다.', 'ok');
      refresh();
    },
  }, 'SIGINT');

  const body = h('div.log', lines.length ? lines.join('\n') : '표시할 로그가 없습니다.');
  // 새 줄이 붙으면 항상 마지막을 보게 한다
  requestAnimationFrame(() => { body.scrollTop = body.scrollHeight; });

  return h('section.card',
    h('div.log-head',
      h('span', title),
      h('span.spacer'),
      proc.last_exit && !proc.running
        ? badge(`exit ${proc.last_exit.exit_code}`, proc.last_exit.exit_code === 0 ? 'pass' : 'fail')
        : null,
      stopBtn),
    body);
}

function processCard() {
  const proc = state.snapshot?.process?.robot || {};
  const voice = state.snapshot?.process?.voice || {};
  return card('프로세스 슬롯', {},
    h('div.list',
      h('div.row',
        h('div.row-main',
          h('div.row-title', 'robot 슬롯'),
          h('div.row-sub', proc.running
            ? `${proc.exe} ${(proc.args || []).join(' ')} · ${fmt.elapsed(proc.elapsed_sec)}`
            : '비어 있음')),
        badge(proc.running ? '실행 중' : '대기', proc.running ? 'running' : '')),
      h('div.row',
        h('div.row-main',
          h('div.row-title', 'voice 슬롯'),
          h('div.row-sub', voice.running ? 'get_keyword' : '비어 있음')),
        badge(voice.running ? '실행 중' : '대기', voice.running ? 'running' : ''))));
}

function paint() {
  if (!refs.root) return;
  clear(refs.left);
  refs.left.append(frameCard(), phaseCard());
  clear(refs.right);
  refs.right.append(rvizCard(), voiceCard(), processCard(), logCard());
}

function rvizCard() {
  return card('3D 뷰 / RViz', { note: 'm0609' },
    h('div.frame-box', { style: { minHeight: '150px' } }, 'RViz 스트림 자리 · m0609'));
}

export default {
  title: '상태',
  mount(root) {
    refs.root = h('div.screen');
    refs.left = h('div', { style: { display: 'flex', flexDirection: 'column', gap: '14px' } });
    refs.right = h('div', { style: { display: 'flex', flexDirection: 'column', gap: '14px' } });
    refs.root.appendChild(h('div.cols-2-1', refs.left, refs.right));
    root.appendChild(refs.root);
    paint();
    unsub = subscribe(() => paint());
    // 프레임 파일은 mtime이 바뀌어도 SSE가 매번 오지 않을 수 있어 별도로 새로 그린다
    frameTimer = setInterval(() => {
      const img = refs.left.querySelector('img');
      if (img) img.src = `/api/status/frame.jpg?kind=${frameKind}&t=${Date.now()}`;
    }, 500);
  },
  unmount() {
    if (unsub) unsub();
    if (frameTimer) clearInterval(frameTimer);
    unsub = frameTimer = null;
    refs.root = null;
  },
};
