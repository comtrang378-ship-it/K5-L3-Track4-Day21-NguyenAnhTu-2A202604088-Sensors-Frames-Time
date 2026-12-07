"""ST2: estimate the LiDAR timestamp delay from LiDAR/odometry yaw rates.

Run with the lab environment:
    python stretch/xcorr_offset.py [--log data/my_log]

The program writes results/stretch_ST2.json and results/stretch_ST2.png.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from lib.io import DEFAULT_LOG, load_log
from lib.poles import scan_centers


def _scan_yaw_rate(log, segment: str = "S3") -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Estimate robot yaw rate from rigid alignment of static pole centers.

    The point centers in one scan are matched to the next scan by pole ID.
    A 2-D rigid fit gives the LiDAR-frame rotation; its negative is the
    platform yaw change. Rates are timestamped with raw (receive-time) scan
    timestamps, so the unknown constant delay remains measurable by lag search.
    """
    t0, t1 = log.segment(segment)
    L = log.lidar
    centers = scan_centers(L, float(log.calib["pole_radius"]))
    scan_stamp = np.asarray(L["scan_stamp"], float)

    per_scan: dict[int, dict[int, np.ndarray]] = {}
    per_scan_time: dict[int, float] = {}
    for sid in np.unique(centers["scan_id"]):
        m = centers["scan_id"] == sid
        # The center fit has a per-pole point time; use their mean as the
        # representative time for this scan's angular measurement.
        t_raw = scan_stamp[int(sid)] + float(np.mean(centers["t_rel"][m]))
        if not (t0 <= t_raw <= t1):
            continue
        per_scan[int(sid)] = {
            int(pid): p[:2] for pid, p in zip(centers["pole_id"][m], centers["c_L"][m])
        }
        per_scan_time[int(sid)] = t_raw

    ids = sorted(per_scan)
    rate_times, lidar_rates, pair_counts = [], [], []
    for sid0, sid1 in zip(ids[:-1], ids[1:]):
        shared = sorted(per_scan[sid0].keys() & per_scan[sid1].keys())
        if len(shared) < 3:
            continue
        X = np.stack([per_scan[sid0][pid] for pid in shared])
        Y = np.stack([per_scan[sid1][pid] for pid in shared])
        Xc = X - X.mean(axis=0)
        Yc = Y - Y.mean(axis=0)
        U, _, Vt = np.linalg.svd(Xc.T @ Yc)
        R_row = U @ Vt
        if np.linalg.det(R_row) < 0:
            U[:, -1] *= -1
            R_row = U @ Vt
        # Row-vector rotation angle is the negative of the robot's yaw change.
        lidar_frame_angle = float(np.arctan2(R_row[0, 1], R_row[0, 0]))
        dt = per_scan_time[sid1] - per_scan_time[sid0]
        if dt <= 0:
            continue
        rate_times.append(0.5 * (per_scan_time[sid0] + per_scan_time[sid1]))
        lidar_rates.append(-lidar_frame_angle / dt)
        pair_counts.append(len(shared))

    if len(rate_times) < 5:
        raise ValueError(
            f"Chỉ có {len(rate_times)} cặp scan hợp lệ trong {segment}; cần ít nhất 5."
        )
    return np.asarray(rate_times), np.asarray(lidar_rates), np.asarray(pair_counts)


def estimate_offset(log, max_lag_ms: float = 300.0, step_ms: float = 1.0) -> dict:
    """Find tau maximizing Pearson correlation of yaw-rate signals.

    LiDAR scan timestamps include the receive delay. For a candidate tau,
    compare the LiDAR-derived rate at (raw time - tau) with odometry yaw rate
    interpolated at that same physical time.
    """
    t_scan, wz_lidar, pair_counts = _scan_yaw_rate(log)
    odom = log.odom
    t_odom = np.asarray(odom["t"], float)
    yaw = np.unwrap(np.asarray(odom["yaw"], float))
    wz_odom = np.gradient(yaw, t_odom)

    grid_ms = np.arange(-max_lag_ms, max_lag_ms + step_ms * 0.5, step_ms)
    correlations = np.full(grid_ms.shape, np.nan)
    counts = np.zeros(grid_ms.shape, dtype=int)
    for i, lag_ms in enumerate(grid_ms):
        tq = t_scan - lag_ms / 1000.0
        valid = (tq >= t_odom[0]) & (tq <= t_odom[-1])
        if np.count_nonzero(valid) < 5:
            continue
        a = wz_lidar[valid]
        b = np.interp(tq[valid], t_odom, wz_odom)
        if np.std(a) < 1e-8 or np.std(b) < 1e-8:
            continue
        correlations[i] = float(np.corrcoef(a, b)[0, 1])
        counts[i] = int(np.count_nonzero(valid))

    if not np.any(np.isfinite(correlations)):
        raise ValueError("Không đủ biến thiên yaw-rate để tính tương quan.")
    best = int(np.nanargmax(correlations))
    return {
        "method": "pearson_cross_correlation_yaw_rate",
        "segment": "S3",
        "tau_ms": float(grid_ms[best]),
        "correlation_peak": float(correlations[best]),
        "n_rate_pairs": int(len(t_scan)),
        "n_common_poles_median": float(np.median(pair_counts)),
        "grid_ms": grid_ms.tolist(),
        "correlation": correlations.tolist(),
        "valid_samples": counts.tolist(),
        "lidar_rate_time_s": t_scan.tolist(),
        "lidar_yaw_rate_rad_s": wz_lidar.tolist(),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", default=str(DEFAULT_LOG), help="thư mục log Day 21")
    parser.add_argument("--max-lag-ms", type=float, default=300.0)
    parser.add_argument("--step-ms", type=float, default=1.0)
    args = parser.parse_args()

    log = load_log(args.log)
    result = estimate_offset(log, args.max_lag_ms, args.step_ms)
    out_dir = ROOT / "results"
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "stretch_ST2.json").write_text(
        json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    fig, ax = plt.subplots(figsize=(8, 4.5))
    ax.plot(result["grid_ms"], result["correlation"], color="tab:blue")
    ax.axvline(result["tau_ms"], color="tab:red", linestyle="--",
               label=f"ước lượng τ = {result['tau_ms']:.1f} ms")
    ax.set(xlabel="Độ trễ thử τ (ms)", ylabel="Tương quan Pearson",
           title="ST2 · Tương quan yaw-rate LiDAR và odometry")
    ax.grid(True, alpha=0.25)
    ax.legend()
    fig.tight_layout()
    fig.savefig(out_dir / "stretch_ST2.png", dpi=150)
    plt.close(fig)
    print(f"tau_ST2 = {result['tau_ms']:.1f} ms; r = {result['correlation_peak']:.3f}")
    print(f"Đã ghi {out_dir / 'stretch_ST2.json'} và stretch_ST2.png")


if __name__ == "__main__":
    main()
