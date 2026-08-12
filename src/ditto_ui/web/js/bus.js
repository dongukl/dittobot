// 상태 버스 - /api/events(SSE) 하나만 구독하고, 화면들은 여기서 갈라 쓴다.
// 화면마다 폴링하면 타이밍이 어긋나고 요청 수도 불필요하게 늘어난다.

const listeners = new Set();

export const state = {
  connected: false,
  snapshot: null,
};

let source = null;
let retryDelay = 1000;

function emit() {
  for (const fn of listeners) {
    try { fn(state.snapshot, state); } catch (e) { console.error('[bus] 리스너 오류', e); }
  }
}

export function subscribe(fn) {
  listeners.add(fn);
  if (state.snapshot) {
    try { fn(state.snapshot, state); } catch (e) { console.error('[bus] 리스너 오류', e); }
  }
  return () => listeners.delete(fn);
}

export function connect() {
  if (source) source.close();
  source = new EventSource('/api/events');

  source.onopen = () => {
    state.connected = true;
    retryDelay = 1000;
    emit();
  };

  source.onmessage = (event) => {
    if (!event.data) return;
    try {
      state.snapshot = JSON.parse(event.data);
      state.connected = true;
      emit();
    } catch (e) {
      console.error('[bus] 스냅샷 파싱 실패', e);
    }
  };

  source.onerror = () => {
    // EventSource는 스스로 재연결하지만, 백엔드가 죽은 경우 상태 표시를 바꿔야 한다.
    state.connected = false;
    emit();
    source.close();
    setTimeout(connect, retryDelay);
    retryDelay = Math.min(retryDelay * 2, 10000);
  };
}

/** 화면이 즉시 최신값을 원할 때 (SSE는 변화가 있을 때만 온다) */
export async function refresh() {
  try {
    const snap = await fetch('/api/status').then((r) => r.json());
    state.snapshot = snap;
    emit();
    return snap;
  } catch {
    return state.snapshot;
  }
}
