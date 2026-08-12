// 실행 단계 - ditto_system이 .runtime/status.json에 쓰는 phase 문자열.
//
// 출처는 robot_replay.py의 display_phase 주석과 task_executor.py의 set_phase 호출 순서다:
//   TOOL_SEARCH(515) -> MOVING(533) -> HAND_SEARCH(588) -> MOVING(618)
//   -> GRASP_WAIT(622) -> HAND_FOLLOW(697) -> MOVING(832) -> DONE(907)
//
// MOVING은 트랙의 칸이 아니다. 한 번 실행에서 네 번 등장하는 '구간'이라
// 칸으로 넣으면 같은 단계가 여러 번 나오는 타임라인이 된다. 대신 직전
// 마일스톤에 커서를 유지한 채 이동 중임을 표시한다.
//
// Home과 상태 화면이 각자 이 목록을 들고 있다가 둘 다 순서가 틀려 있었다.
// 한 곳에서만 정의한다.

export const PHASES = ['IDLE', 'TOOL_SEARCH', 'HAND_SEARCH', 'GRASP_WAIT', 'HAND_FOLLOW', 'DONE'];

export const PHASE_KO = {
  IDLE: '대기',
  TOOL_SEARCH: '도구 탐색',
  HAND_SEARCH: '손 탐색',
  GRASP_WAIT: '파지 대기',
  HAND_FOLLOW: '손 추종',
  DONE: '완료',
  MOVING: '이동 중',
};

// 마지막으로 지나간 마일스톤. MOVING 동안 커서를 어디에 둘지 정하는 데만 쓴다.
// (첫 진입이 MOVING 한가운데면 IDLE에서 시작했다가 다음 마일스톤에서 맞춰진다)
let lastMilestone = 'IDLE';

/**
 * 스냅샷의 phase를 트랙 위치로 푼다.
 * @returns {{cursor:number, moving:boolean, known:boolean, label:string}}
 */
export function resolvePhase(phase) {
  const idx = PHASES.indexOf(phase);
  if (idx >= 0) {
    lastMilestone = phase;
    return { cursor: idx, moving: false, known: true, label: PHASE_KO[phase] };
  }
  const cursor = Math.max(0, PHASES.indexOf(lastMilestone));
  if (phase === 'MOVING') {
    return { cursor, moving: true, known: true, label: PHASE_KO.MOVING };
  }
  // 모르는 문자열이면 원문을 그대로 보여준다. 조용히 '대기'로 뭉개면
  // 새 phase가 생겼을 때 아무도 눈치채지 못한다.
  return { cursor, moving: false, known: false, label: phase || '—' };
}

/**
 * DONE은 성공과 실패에 모두 쓰인다 (task_executor.py:935 `set_phase("DONE", f"실패: ...")`,
 * robot_replay.py:1100 `"[Aborted - error]"`). 초록 '완료'만 보여주면 실패를 성공으로 읽는다.
 */
export function isFailure(statusText) {
  return /실패|Aborted|Rejected/i.test(String(statusText || ''));
}
