"""
smooth_trajectory.py  (v2)

목적: "노이즈 제거". 사람 동작(Strike / Brush reversal / 속도 프로파일)을
바꾸지 않는다.

[기존 문제 - 실제 데이터로 확인됨]
  - 기존 median(5) + 이동평균(3) + 5mm/3deg 다운샘플링은 ~2Hz 저해상도
    데이터 위에서 동작해서, hammering raw의 Z 방향 반전 3~8회가 smoothing 후
    1회로 사라졌다 (strike 소멸). smoothing 실패 사례.

[새 설계]
  1) 후보 필터 여러 개(Savitzky-Golay 창 2종, One-Euro, 기존 median+MA)를
     실제 데이터에 적용해 보고,
       - 방향 반전 개수(prominence 기반, 노이즈 무시) 보존 여부
       - 원본 대비 RMSE / 경로 길이 비 / 피크 속도 비
     를 채점해서 "동작을 보존하면서 노이즈를 가장 줄이는" 필터를 선택한다.
  2) Orientation(quaternion)은 Euler 성분별 평균 금지 — 부호 연속화 후
     작은 윈도우 Markley quaternion 평균 (rotation-aware).
  3) 다운샘플링 없음: RAW -> FILTERED DENSE. 포인트 감축은 skill 생성
     단계(segment_trajectory.py)의 일이다.
  4) v1(레거시 x/y/z/yaw)과 v2(dittobot_demo_v2) 입력 모두 지원.

사용:
    ros2 run ditto_system smooth_trajectory <skills/raw/xxx.json>
    출력: <SKILLS_ROOT>/smooth/xxx_smoothed.json + 비교 플롯 PNG
"""

import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import median_filter, uniform_filter1d
from scipy.signal import butter, filtfilt, savgol_filter

from .paths import SMOOTH_DIR, ensure_dirs
from . import pose_estimation as pe

REVERSAL_PROMINENCE_MM = 15.0   # 이보다 작은 굴곡은 노이즈로 보고 반전으로 안 침
QUAT_SMOOTH_WINDOW = 5

# 손떨림(tremor) 제거용 저역통과 컷오프 후보 [Hz].
# 사람의 의도적 동작은 대략 2~3Hz 이하, 생리적 손떨림은 4~12Hz 대역이라
# 주파수로 분리 가능하다. 낮은 컷오프부터 시도한다.
TREMOR_CUTOFF_HZ_CANDIDATES = [2.0, 3.0, 4.5]

# 저역통과 채택 조건: "동작 규모"의 반전이 보존되어야 한다.
# hammering strike/brushing 왕복은 보통 수십 mm 이상이고, 15~20mm 수준의
# 미세 반등은 손떨림/반동이다 (실데이터: strike 5개는 전부 >=20mm, 손떨림
# 반등 4개는 15~20mm 대역). 이 기준 미만의 잔반전은 제거 대상으로 본다.
TREMOR_PRESERVE_PROMINENCE_MM = 20.0
TREMOR_MIN_PEAKVEL_RATIO = 0.9   # strike 피크 속도가 이 비율 아래로 죽으면 기각


# ---------------------------------------------------------------------------
# 로드 (v1 / v2)
# ---------------------------------------------------------------------------
def load_trajectory(path):
    """반환: (data, t(N,), pos(N,3)[mm], quat(N,4) 또는 None, kind)"""
    with open(path) as f:
        data = json.load(f)

    if data.get("format") == "dittobot_demo_v2":
        frames = [f for f in data["frames"] if f["tracking"]["valid"] and f.get("tool_pose_base")]
        if len(frames) < 5:
            raise ValueError(f"유효 프레임이 {len(frames)}개뿐입니다 (v2)")
        t = np.array([f["time_sec"] for f in frames])
        pos = np.array([f["tool_pose_base"]["position_mm"] for f in frames])
        quat = np.array([f["tool_pose_base"]["orientation_xyzw"] for f in frames])
        quat = pe.ensure_quat_continuity(quat)
        return data, t, pos, quat, "v2"

    frames = data["frames"]
    t = np.array([f["time"] for f in frames])
    pos = np.array([[f["x"], f["y"], f["z"]] for f in frames])
    yaw = np.radians(np.array([f["yaw"] for f in frames]))
    # v1 yaw(이미지 평면 PCA) -> z축 회전 quaternion으로 승격 (정보 보존용)
    quat = np.stack([np.zeros_like(yaw), np.zeros_like(yaw),
                     np.sin(yaw / 2), np.cos(yaw / 2)], axis=1)
    return data, t, pos, quat, "v1"


# ---------------------------------------------------------------------------
# 방향 반전 카운트 (prominence 기반 — 노이즈 반전 무시)
# ---------------------------------------------------------------------------
def count_reversals(values: np.ndarray, prominence: float = REVERSAL_PROMINENCE_MM) -> int:
    """단조 구간이 prominence 이상 진행됐다가 반대로 prominence 이상 되돌아가는
    횟수. (미소 지터는 무시)"""
    if len(values) < 3:
        return 0
    count = 0
    direction = 0
    anchor = values[0]
    for v in values[1:]:
        delta = v - anchor
        if direction == 0:
            if abs(delta) >= prominence:
                direction = 1 if delta > 0 else -1
                anchor = v
        elif direction == 1:
            if v > anchor:
                anchor = v
            elif anchor - v >= prominence:
                count += 1
                direction = -1
                anchor = v
        else:
            if v < anchor:
                anchor = v
            elif v - anchor >= prominence:
                count += 1
                direction = 1
                anchor = v
    return count


def dominant_axis(pos: np.ndarray) -> int:
    return int(np.argmax(pos.max(axis=0) - pos.min(axis=0)))


# ---------------------------------------------------------------------------
# 후보 필터
# ---------------------------------------------------------------------------
def _sg(values, window, poly=3):
    window = min(window, len(values) if len(values) % 2 == 1 else len(values) - 1)
    if window < poly + 2:
        return values.copy()
    if window % 2 == 0:
        window -= 1
    return savgol_filter(values, window_length=window, polyorder=min(poly, window - 1))


def _one_euro(values, t, min_cutoff=1.5, beta=0.02, d_cutoff=1.0):
    """One-Euro filter (시간 인지). 빠른 움직임에서는 필터를 약하게 걸어
    strike 같은 급가속을 보존한다."""
    out = np.empty_like(values, dtype=float)
    out[0] = values[0]
    dx_prev = 0.0
    for i in range(1, len(values)):
        dt = max(t[i] - t[i - 1], 1e-3)
        # 미분 추정 + 저역통과
        dx = (values[i] - out[i - 1]) / dt
        alpha_d = 1.0 / (1.0 + 1.0 / (2 * np.pi * d_cutoff * dt))
        dx_hat = alpha_d * dx + (1 - alpha_d) * dx_prev
        dx_prev = dx_hat
        cutoff = min_cutoff + beta * abs(dx_hat)
        alpha = 1.0 / (1.0 + 1.0 / (2 * np.pi * cutoff * dt))
        out[i] = alpha * values[i] + (1 - alpha) * out[i - 1]
    return out


def _legacy(values):
    return uniform_filter1d(median_filter(values, size=5, mode="nearest"), size=3, mode="nearest")


def tremor_lowpass(pos: np.ndarray, t: np.ndarray, cutoff_hz: float) -> np.ndarray:
    """Zero-phase Butterworth 저역통과 (filtfilt — 시간 지연/위상 왜곡 없음).
    손떨림 대역만 깎고 의도적 동작(저주파)은 보존한다."""
    if len(pos) < 15:
        return pos.copy()
    dt = float(np.median(np.diff(t)))
    if dt <= 0:
        return pos.copy()
    nyquist = 0.5 / dt
    if cutoff_hz >= nyquist * 0.95:
        return pos.copy()
    b, a = butter(2, cutoff_hz / nyquist)
    return np.column_stack([filtfilt(b, a, pos[:, i]) for i in range(3)])


def apply_tremor_removal(best_pos: np.ndarray, t: np.ndarray):
    """동작 규모(TREMOR_PRESERVE_PROMINENCE_MM)의 반전과 strike 피크 속도를
    보존하는 가장 낮은 컷오프의 저역통과를 적용.
    반환: (filtered_pos, cutoff or None)"""
    axis = dominant_axis(best_pos)
    rev_target = count_reversals(best_pos[:, axis], TREMOR_PRESERVE_PROMINENCE_MM)
    v_ref = velocity_profile(best_pos, t)
    peak_ref = v_ref.max() if len(v_ref) else 0.0
    for cutoff in TREMOR_CUTOFF_HZ_CANDIDATES:
        cand = tremor_lowpass(best_pos, t, cutoff)
        if count_reversals(cand[:, axis], TREMOR_PRESERVE_PROMINENCE_MM) != rev_target:
            continue
        if peak_ref > 0:
            peak_ratio = velocity_profile(cand, t).max() / peak_ref
            if peak_ratio < TREMOR_MIN_PEAKVEL_RATIO:
                continue
        return cand, cutoff
    return best_pos, None


def candidate_filters(pos: np.ndarray, t: np.ndarray):
    """{이름: (N,3) smoothed pos}"""
    cands = {}
    cands["savgol_w7"] = np.column_stack([_sg(pos[:, i], 7) for i in range(3)])
    cands["savgol_w11"] = np.column_stack([_sg(pos[:, i], 11) for i in range(3)])
    cands["one_euro"] = np.column_stack([_one_euro(pos[:, i], t) for i in range(3)])
    cands["legacy_median_ma"] = np.column_stack([_legacy(pos[:, i]) for i in range(3)])
    return cands


# ---------------------------------------------------------------------------
# 평가 지표
# ---------------------------------------------------------------------------
def path_length(pos):
    return float(np.sum(np.linalg.norm(np.diff(pos, axis=0), axis=1))) if len(pos) > 1 else 0.0


def velocity_profile(pos, t):
    dt = np.diff(t)
    dt[dt <= 0] = 1e-3
    return np.linalg.norm(np.diff(pos, axis=0), axis=1) / dt


def evaluate(raw_pos, smooth_pos, t):
    axis = dominant_axis(raw_pos)
    rev_raw = count_reversals(raw_pos[:, axis])
    rev_smooth = count_reversals(smooth_pos[:, axis])
    err = np.linalg.norm(raw_pos - smooth_pos, axis=1)
    v_raw = velocity_profile(raw_pos, t)
    v_smooth = velocity_profile(smooth_pos, t)
    pl_raw = path_length(raw_pos)
    metrics = {
        "dominant_axis": "xyz"[axis],
        "reversals_raw": rev_raw,
        "reversals_smoothed": rev_smooth,
        "reversal_preserved": rev_smooth == rev_raw,
        "position_rmse_mm": round(float(np.sqrt(np.mean(err ** 2))), 3),
        "max_position_deviation_mm": round(float(err.max()), 3),
        "path_length_ratio": round(path_length(smooth_pos) / pl_raw, 4) if pl_raw > 0 else 1.0,
        "peak_velocity_ratio": round(float(v_smooth.max() / v_raw.max()), 4) if v_raw.max() > 0 else 1.0,
        "velocity_profile_rmse_mm_s": round(float(np.sqrt(np.mean((v_raw - v_smooth) ** 2))), 2),
    }
    return metrics


def score(metrics):
    """작을수록 좋음. 반전 소실은 사실상 탈락 수준의 패널티."""
    s = 0.0
    if not metrics["reversal_preserved"]:
        s += 1000.0 * abs(metrics["reversals_raw"] - metrics["reversals_smoothed"])
    s += metrics["position_rmse_mm"]                     # 원본에서 덜 벗어날수록 좋음
    s += 10.0 * abs(1.0 - metrics["path_length_ratio"])  # 경로 길이 보존
    s += 10.0 * max(0.0, 0.85 - metrics["peak_velocity_ratio"])  # 피크 속도(strike) 보존
    return s


# ---------------------------------------------------------------------------
# quaternion smoothing (rotation-aware)
# ---------------------------------------------------------------------------
def smooth_quats(quats: np.ndarray, window: int = QUAT_SMOOTH_WINDOW) -> np.ndarray:
    q = pe.ensure_quat_continuity(quats)
    half = window // 2
    out = np.empty_like(q)
    for i in range(len(q)):
        lo, hi = max(0, i - half), min(len(q), i + half + 1)
        out[i] = pe.average_quats_xyzw(q[lo:hi])
    return pe.ensure_quat_continuity(out)


def orientation_rmse_deg(q_a, q_b):
    dots = np.abs(np.sum(q_a * q_b, axis=1)).clip(-1, 1)
    ang = np.degrees(2 * np.arccos(dots))
    return round(float(np.sqrt(np.mean(ang ** 2))), 3)


# ---------------------------------------------------------------------------
# 메인 처리
# ---------------------------------------------------------------------------
def process(path: str) -> str:
    ensure_dirs()
    data, t, pos, quat, kind = load_trajectory(path)
    n = len(t)

    cands = candidate_filters(pos, t)
    results = {name: evaluate(pos, sp, t) for name, sp in cands.items()}
    best_name = min(results, key=lambda k: score(results[k]))
    best_pos = cands[best_name]

    # --- 손떨림 제거 (2단계): 후보 필터가 남긴 고주파 미세 지터를 저역통과로
    #     제거. 반전이 사라지지 않는 가장 낮은 컷오프를 자동 선택. ---
    pathlen_before = path_length(best_pos)
    best_pos, tremor_cutoff = apply_tremor_removal(best_pos, t)
    if tremor_cutoff is not None:
        removed = pathlen_before - path_length(best_pos)
        print(f"[손떨림 제거] Butterworth {tremor_cutoff}Hz 저역통과 적용 "
              f"(지터 경로 {removed:.1f}mm 제거, 반전 보존)")
        best_name = f"{best_name}+lowpass{tremor_cutoff}Hz"
    best_metrics = evaluate(pos, best_pos, t)

    quat_s = smooth_quats(quat) if quat is not None else None
    if quat_s is not None:
        best_metrics["orientation_rmse_deg"] = orientation_rmse_deg(quat, quat_s)

    print(f"\n[스무딩 알고리즘 비교] ({n} frames, dominant axis={best_metrics['dominant_axis']})")
    for name, m in results.items():
        mark = " <== 선택" if best_name.startswith(name) else ""
        print(f"  {name:>18}: reversal {m['reversals_raw']}->{m['reversals_smoothed']} "
              f"rmse {m['position_rmse_mm']}mm pathlen x{m['path_length_ratio']} "
              f"peakvel x{m['peak_velocity_ratio']}{mark}")
    if not best_metrics["reversal_preserved"]:
        ax = dominant_axis(pos)
        rev_motion_raw = count_reversals(pos[:, ax], TREMOR_PRESERVE_PROMINENCE_MM)
        rev_motion_out = count_reversals(best_pos[:, ax], TREMOR_PRESERVE_PROMINENCE_MM)
        if tremor_cutoff is not None and rev_motion_raw == rev_motion_out:
            print(f"[확인] 동작 규모(>={TREMOR_PRESERVE_PROMINENCE_MM:.0f}mm) 반전은 "
                  f"{rev_motion_raw}개 전부 보존됨 — 사라진 것은 손떨림 잔반전"
                  f"({REVERSAL_PROMINENCE_MM:.0f}~{TREMOR_PRESERVE_PROMINENCE_MM:.0f}mm)뿐입니다.")
        else:
            print("[경고] 어떤 필터도 방향 반전을 완전히 보존하지 못했습니다. "
                  "원본 노이즈가 크거나 prominence 설정을 확인하세요.")

    # --- 저장 (dense — 다운샘플링 없음) ---
    base = os.path.basename(path)
    out_path = os.path.join(SMOOTH_DIR, base.replace(".json", "_smoothed.json"))

    if kind == "v2":
        out_frames = []
        valid_frames = [f for f in data["frames"] if f["tracking"]["valid"] and f.get("tool_pose_base")]
        for i, f in enumerate(valid_frames):
            nf = json.loads(json.dumps(f))  # deep copy
            nf["tool_pose_base"]["position_mm"] = [round(float(v), 3) for v in best_pos[i]]
            nf["tool_pose_base"]["orientation_xyzw"] = [round(float(v), 6) for v in quat_s[i]]
            out_frames.append(nf)
        out_data = {**data, "frames": out_frames,
                    "smoothing": {"algorithm": best_name, "metrics": best_metrics,
                                  "candidates": results}}
    else:
        yaw_s = np.degrees(np.arctan2(
            2 * (quat_s[:, 3] * quat_s[:, 2]), 1 - 2 * quat_s[:, 2] ** 2))
        out_frames = [
            {**f, "x": float(best_pos[i, 0]), "y": float(best_pos[i, 1]),
             "z": float(best_pos[i, 2]), "yaw": float(yaw_s[i])}
            for i, f in enumerate(data["frames"])
        ]
        out_data = {**data, "frames": out_frames,
                    "smoothing": {"algorithm": best_name, "metrics": best_metrics,
                                  "candidates": results}}

    with open(out_path, "w") as f:
        json.dump(out_data, f, indent=2)
    print(f"[저장] {out_path}  (원본 {n} -> 스무딩 {len(out_frames)}, 다운샘플링 없음)")

    plot_comparison(t, pos, best_pos, best_name,
                    os.path.join(SMOOTH_DIR, base.replace(".json", "_compare.png")))
    return out_path


def plot_comparison(t, raw_pos, smooth_pos, algo_name, out_png):
    fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for i, label in enumerate(["x (mm)", "y (mm)", "z (mm)"]):
        axes[i].plot(t, raw_pos[:, i], "o--", color="lightcoral", label="raw", alpha=0.5, markersize=3)
        axes[i].plot(t, smooth_pos[:, i], "-", color="steelblue", label=f"smoothed ({algo_name})")
        axes[i].set_ylabel(label)
        axes[i].legend(loc="upper right", fontsize=8)
    axes[-1].set_xlabel("time (s)")
    fig.suptitle("Trajectory: raw vs smoothed (dense, motion-preserving)")
    fig.tight_layout()
    fig.savefig(out_png, dpi=120)
    plt.close(fig)
    print(f"[저장] {out_png}")


def main():
    if len(sys.argv) < 2:
        print("사용법: ros2 run ditto_system smooth_trajectory <raw json 경로>")
        sys.exit(1)
    process(sys.argv[1])


if __name__ == "__main__":
    main()
