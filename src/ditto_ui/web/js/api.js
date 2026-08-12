// API 클라이언트 - 에러 표시(토스트)를 한 곳에서 처리한다.
// 백엔드는 실패 시 {detail: "..."} 를 준다 (FastAPI 기본 형태).

import { h } from './dom.js';

let toastRoot = null;

export function toast(message, kind = '', title = '') {
  if (!toastRoot) toastRoot = document.getElementById('toasts');
  const node = h('div.toast' + (kind ? '.' + kind : ''),
    title ? h('div.toast-title', title) : null,
    h('div.toast-body', message));
  toastRoot.appendChild(node);
  setTimeout(() => {
    node.style.transition = 'opacity .2s';
    node.style.opacity = '0';
    setTimeout(() => node.remove(), 220);
  }, kind === 'error' ? 7000 : 3600);
  return node;
}

export class ApiError extends Error {
  constructor(status, detail, payload) {
    super(detail);
    this.status = status;
    this.detail = detail;
    this.payload = payload;
  }
}

async function request(method, path, body, { quiet = false } = {}) {
  let response;
  try {
    response = await fetch(path, {
      method,
      headers: body === undefined ? {} : { 'Content-Type': 'application/json' },
      body: body === undefined ? undefined : JSON.stringify(body),
    });
  } catch (e) {
    const err = new ApiError(0, `백엔드에 연결할 수 없습니다 (${path})`, null);
    if (!quiet) toast(err.detail, 'error', '네트워크 오류');
    throw err;
  }

  const text = await response.text();
  let payload = null;
  try { payload = text ? JSON.parse(text) : null; } catch { payload = text; }

  if (!response.ok) {
    const detail = (payload && payload.detail) || response.statusText || `HTTP ${response.status}`;
    const err = new ApiError(response.status, String(detail), payload);
    if (!quiet) {
      toast(err.detail, 'error', response.status === 409 ? '로봇 슬롯 사용 중' : `오류 ${response.status}`);
    }
    throw err;
  }
  return payload;
}

export const api = {
  get: (path, opts) => request('GET', path, undefined, opts),
  post: (path, body, opts) => request('POST', path, body ?? {}, opts),
  put: (path, body, opts) => request('PUT', path, body ?? {}, opts),
  del: (path, opts) => request('DELETE', path, undefined, opts),
};

// --- 모달 ---
export function modal({ title, sub, body, confirmText = '확인', cancelText = '취소', danger = false }) {
  return new Promise((resolve) => {
    const root = document.getElementById('modal-root');
    const close = (value) => {
      root.hidden = true;
      root.replaceChildren();
      document.removeEventListener('keydown', onKey);
      resolve(value);
    };
    const onKey = (e) => {
      if (e.key === 'Escape') close(false);
      if (e.key === 'Enter') close(true);
    };
    const box = h('div.modal',
      h('h2', title),
      sub ? h('p.modal-sub', sub) : null,
      body ? h('div.modal-body', body) : null,
      h('div.modal-actions',
        h('button.btn', { onclick: () => close(false) }, cancelText),
        h('button.btn' + (danger ? '.danger' : '.primary'), { onclick: () => close(true) }, confirmText)));
    root.replaceChildren(box);
    root.hidden = false;
    root.onclick = (e) => { if (e.target === root) close(false); };
    document.addEventListener('keydown', onKey);
  });
}

export function infoModal(title, body, sub = '') {
  return new Promise((resolve) => {
    const root = document.getElementById('modal-root');
    const close = () => { root.hidden = true; root.replaceChildren(); resolve(true); };
    const box = h('div.modal',
      h('h2', title),
      sub ? h('p.modal-sub', sub) : null,
      h('div.modal-body', body),
      h('div.modal-actions', h('button.btn.primary', { onclick: close }, '닫기')));
    root.replaceChildren(box);
    root.hidden = false;
    root.onclick = (e) => { if (e.target === root) close(); };
  });
}
