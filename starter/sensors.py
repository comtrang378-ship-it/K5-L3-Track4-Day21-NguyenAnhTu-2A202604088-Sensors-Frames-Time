"""CP1 · Cảm biến: tần số lấy mẫu, độ cũ của mẫu, trôi của IMU (slide 7–14).

Mọi thời gian tính bằng giây, mọi mảng là numpy.
"""
from __future__ import annotations

import numpy as np


def stream_stats(t) -> dict:
    """Thống kê một luồng số đo từ mảng timestamp tăng dần."""
    t = np.asarray(t, dtype=float).reshape(-1)

    if len(t) < 2:
        raise ValueError("Cần ít nhất 2 timestamp")

    if not np.all(np.isfinite(t)):
        raise ValueError("Timestamp phải là số hữu hạn")

    dt = np.diff(t)

    if np.any(dt <= 0):
        raise ValueError("Timestamp phải tăng dần")

    period = float(np.median(dt))
    rate = 1.0 / period

    jitter = float(np.percentile(np.abs(dt - period), 95) * 1000)

    # Khoảng mất mẫu: dt lớn hơn 1.5 lần chu kỳ trung vị
    gap_indices = np.where(dt > 1.5 * period)[0]

    gaps = [
        [float(t[i]), float(dt[i])]
        for i in gap_indices
    ]

    return {
        "n": int(len(t)),
        "rate_hz": float(rate),
        "period_ms_median": float(period * 1000),
        "jitter_ms_p95": jitter,
        "gaps": gaps,
    }


def sample_age(t_stream, t_query) -> np.ndarray:
    """Độ cũ của mẫu mới nhất có timestamp <= từng t_query."""
    t_stream = np.asarray(t_stream, dtype=float).reshape(-1)
    t_query = np.asarray(t_query, dtype=float)

    if len(t_stream) == 0:
        return np.full(t_query.shape, np.nan, dtype=float)

    if not np.all(np.isfinite(t_stream)):
        raise ValueError("Timestamp của stream phải hữu hạn")

    if np.any(np.diff(t_stream) < 0):
        raise ValueError("t_stream phải tăng dần")

    # side='right': nếu timestamp bằng nhau thì chọn mẫu cuối cùng
    indices = np.searchsorted(t_stream, t_query, side="right") - 1

    result = np.full(t_query.shape, np.nan, dtype=float)

    valid = indices >= 0
    result[valid] = t_query[valid] - t_stream[indices[valid]]

    return result



def integrate_gyro(t, w) -> np.ndarray:
    """Tích phân tốc độ góc bằng quy tắc hình thang."""
    t = np.asarray(t, dtype=float).reshape(-1)
    w = np.asarray(w, dtype=float).reshape(-1)

    if len(t) != len(w):
        raise ValueError("t và w phải có cùng số phần tử")

    if len(t) == 0:
        return np.array([], dtype=float)

    if len(t) == 1:
        return np.zeros(1, dtype=float)

    if not np.all(np.isfinite(t)) or not np.all(np.isfinite(w)):
        raise ValueError("t và w phải chứa các giá trị hữu hạn")

    dt = np.diff(t)

    if np.any(dt <= 0):
        raise ValueError("Timestamp phải tăng dần")

    # Tích phân hình thang:
    # psi[i] = psi[i-1] + (w[i-1] + w[i]) / 2 * dt
    increments = 0.5 * (w[:-1] + w[1:]) * dt

    psi = np.zeros(len(t), dtype=float)
    psi[1:] = np.cumsum(increments)

    return psi


def dead_reckon(t, a, v0: float = 0.0, p0: float = 0.0) -> np.ndarray:
    """Tích phân gia tốc hai lần bằng quy tắc hình thang."""
    t = np.asarray(t, dtype=float).reshape(-1)
    a = np.asarray(a, dtype=float).reshape(-1)

    if len(t) != len(a):
        raise ValueError("t và a phải có cùng số phần tử")

    if len(t) == 0:
        return np.array([], dtype=float)

    if len(t) == 1:
        return np.array([float(p0)], dtype=float)

    if not np.all(np.isfinite(t)) or not np.all(np.isfinite(a)):
        raise ValueError("t và a phải chứa các giá trị hữu hạn")

    dt = np.diff(t)

    if np.any(dt <= 0):
        raise ValueError("Timestamp phải tăng dần")

    # Tích phân gia tốc để lấy vận tốc
    v = np.empty(len(t), dtype=float)
    v[0] = float(v0)

    v[1:] = v0 + np.cumsum(
        0.5 * (a[:-1] + a[1:]) * dt
    )

    # Tích phân vận tốc để lấy vị trí
    p = np.empty(len(t), dtype=float)
    p[0] = float(p0)

    p[1:] = p0 + np.cumsum(
        0.5 * (v[:-1] + v[1:]) * dt
    )

    return p

# ---------------------------------------------------------------- cho sẵn
def outage_report(outage: dict) -> dict:
    """Sai số vị trí cuối (m) của từng nguồn sau 30 s mất GNSS."""
    true_final = float(outage["true_final"])
    imu = dead_reckon(outage["t_imu"], outage["acc_x"], v0=float(outage["v0"]), p0=float(outage["p0"]))[-1]
    enc = float(outage["p0"]) + float(outage["enc_dist"][-1])
    hold = float(outage["gnss_last"])
    return {
        "duration_s": float(outage["t_imu"][-1] - outage["t_imu"][0]),
        "true_distance_m": true_final,
        "err_imu_m": abs(imu - true_final),
        "err_encoder_m": abs(enc - true_final),
        "err_gnss_hold_m": abs(hold - true_final),
        "err_mean_imu_encoder_m": abs(0.5 * (imu + enc) - true_final),
    }


def drift_report(imu: dict, t0: float, t1: float) -> dict:
    """Trôi yaw khi robot đứng yên trong [t0, t1]: mọi góc tích phân được đều là sai số."""
    m = (imu["t"] >= t0) & (imu["t"] <= t1)
    t, w = imu["t"][m], imu["gyro_z"][m]
    psi = integrate_gyro(t, w)
    bias = float(np.mean(w))
    return {"window_s": [float(t[0]), float(t[-1])], "gyro_bias_est_rad_s": bias,
            "yaw_drift_rad": float(psi[-1]),
            "yaw_drift_60s_extrapolated_deg": float(np.degrees(bias * 60.0))}
