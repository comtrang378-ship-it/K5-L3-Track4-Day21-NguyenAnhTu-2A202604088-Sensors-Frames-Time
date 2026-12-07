"""CP5 · Thời gian (slide 41–50, 52).

Mỗi điểm LiDAR được đo lúc t_point = scan_stamp − tau + t_rel. Driver gắn scan_stamp lúc nhận dữ liệu,
nên scan_stamp trễ hơn thời điểm bắt đầu thật của vòng quét một khoảng tau; tau là đại lượng cần tìm.
Camera đo lúc t_meas (giữa lúc phơi sáng).
odom: dict các mảng t, x, y, yaw (100 Hz) là pose của {B} trong {W}.
"""
from __future__ import annotations

import numpy as np

from lib.metrics import line_rms
from lib.poles import scan_centers

from . import camera, frames


class ExtrapolationError(ValueError):
    """Thời điểm truy vấn nằm ngoài khoảng có dữ liệu pose (không ngoại suy, giống tf2)."""


def interp_pose(t_query, odom: dict):
    """Nội suy pose (x, y, yaw) theo timestamp, không ngoại suy."""
    tq = np.asarray(t_query, dtype=float)
    t = np.asarray(odom["t"], dtype=float).reshape(-1)
    x = np.asarray(odom["x"], dtype=float).reshape(-1)
    y = np.asarray(odom["y"], dtype=float).reshape(-1)
    yaw = np.asarray(odom["yaw"], dtype=float).reshape(-1)

    if not (t.size == x.size == y.size == yaw.size):
        raise ValueError("Các mảng odom phải có cùng số phần tử.")
    if t.size < 2:
        raise ValueError("Cần ít nhất hai mẫu odom để nội suy.")
    if not np.all(np.isfinite(t)) or np.any(np.diff(t) <= 0):
        raise ValueError("odom['t'] phải hữu hạn và tăng nghiêm ngặt.")

    if np.any(~np.isfinite(tq)):
        raise ValueError("t_query phải hữu hạn.")
    if np.any(tq < t[0]) or np.any(tq > t[-1]):
        raise ExtrapolationError(
            f"Thời điểm truy vấn nằm ngoài [{t[0]}, {t[-1]}]."
        )

    yaw_unwrapped = np.unwrap(yaw)

    xq = np.interp(tq, t, x)
    yq = np.interp(tq, t, y)
    yawq = np.interp(tq, t, yaw_unwrapped)

    return (
        np.asarray(xq, dtype=float),
        np.asarray(yq, dtype=float),
        np.asarray(yawq, dtype=float),
    )


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Đưa tâm cọc từ thời điểm LiDAR sang mốc thời gian camera rồi chiếu pixel."""
    c_L = np.asarray(c_L, dtype=float)
    if c_L.ndim == 1:
        c_L = c_L.reshape(1, 3)

    tp = np.asarray(t_point, dtype=float).reshape(-1)
    tc = np.asarray(t_cam, dtype=float).reshape(-1)

    if c_L.ndim != 2 or c_L.shape[1] != 3:
        raise ValueError("c_L phải có shape (N, 3).")
    if not (len(c_L) == len(tp) == len(tc)):
        raise ValueError("c_L, t_point và t_cam phải có cùng số phần tử.")

    if len(c_L) == 0:
        return np.empty((0, 2), dtype=float)

    # {L} -> {B} tại thời điểm đo LiDAR.
    p_B = frames.transform(calib["T_B_L"], c_L)

    # {B}(t_point) -> {W}.
    xp, yp, yawp = interp_pose(tp, odom)
    Rp = lib_rot_z_batch(yawp)
    trans_p = np.column_stack((xp, yp, np.zeros(len(xp))))
    p_W = np.einsum("nij,nj->ni", Rp, p_B) + trans_p

    # {W} -> {B}(t_cam).
    xc, yc, yawc = interp_pose(tc, odom)
    Rc = lib_rot_z_batch(yawc)
    trans_c = np.column_stack((xc, yc, np.zeros(len(xc))))
    p_B_cam = np.einsum(
        "nji,nj->ni",
        Rc,
        p_W - trans_c,
    )

    # {B} -> {C}.
    T_C_B = frames.inv_T(calib["T_B_C"])
    p_C = frames.transform(T_C_B, p_B_cam)

    # Chiếu sang pixel.
    uv, valid = camera.project(calib["K"], p_C)
    uv = np.asarray(uv, dtype=float)
    valid = np.asarray(valid, dtype=bool).reshape(-1)

    uv[~valid] = np.nan
    return uv

def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau bằng tìm kiếm lưới thô và lưới mịn."""
    if grid_ms is None:
        grid_ms = np.arange(-50.0, 250.0 + 1e-9, 2.0)
    else:
        grid_ms = np.asarray(grid_ms, dtype=float).reshape(-1)

    if grid_ms.size == 0 or not np.all(np.isfinite(grid_ms)):
        raise ValueError("grid_ms phải chứa các giá trị hữu hạn.")

    def evaluate(grid):
        per_segment = {name: [] for name in segments}
        total = []

        for tau_ms in grid:
            tau = float(tau_ms) / 1000.0
            weighted_sq = 0.0
            total_n = 0

            for name in segments:
                try:
                    rms, n = tau_cost(log, calib, tau, name)
                except ExtrapolationError:
                    rms, n = float("nan"), 0

                per_segment[name].append(float(rms))

                if n > 0 and np.isfinite(rms):
                    weighted_sq += (rms ** 2) * n
                    total_n += n

            total.append(
                float(np.sqrt(weighted_sq / total_n))
                if total_n > 0 else float("nan")
            )

        return per_segment, np.asarray(total, dtype=float)

    # Lưới thô.
    coarse = np.sort(np.unique(grid_ms))
    coarse_curves, coarse_total = evaluate(coarse)

    if not np.any(np.isfinite(coarse_total)):
        raise ValueError("Không có giá trị tau nào có dữ liệu hợp lệ.")

    best_idx = int(np.nanargmin(coarse_total))
    best_ms = float(coarse[best_idx])

    # Lưới mịn: ±3 ms quanh nghiệm thô, bước 0.25 ms.
    fine = np.arange(best_ms - 3.0, best_ms + 3.0 + 1e-9, 0.25)
    fine_curves, fine_total = evaluate(fine)

    if not np.any(np.isfinite(fine_total)):
        raise ValueError("Không tìm được tau hợp lệ trên lưới mịn.")

    fine_best_idx = int(np.nanargmin(fine_total))
    tau_best = float(fine[fine_best_idx] / 1000.0)

    curves = {
        "grid_ms": coarse,
        **{
            name: np.asarray(values, dtype=float)
            for name, values in coarse_curves.items()
        },
        "total": coarse_total,
    }

    return tau_best, curves


def world_shift(log, calib: dict, tau: float) -> dict:
    """Đưa tâm cọc sang W và tính độ dời giữa các đoạn."""
    L = log.lidar
    cen = scan_centers(L, calib["pole_radius"])

    scan_stamp = np.asarray(L["scan_stamp"], dtype=float)
    t_point = scan_stamp[cen["scan_id"]] - float(tau) + cen["t_rel"]

    # Đưa toàn bộ tâm cọc từ L sang B.
    c_B = frames.transform(calib["T_B_L"], cen["c_L"])

    def centers_in_segment(segment):
        t0, t1 = log.segment(segment)
        mask = (t_point >= t0) & (t_point <= t1)

        if not np.any(mask):
            return {}

        ts = t_point[mask]
        points_B = c_B[mask]
        pole_ids = cen["pole_id"][mask]

        x, y, yaw = interp_pose(ts, log.odom)
        R = lib_rot_z_batch(yaw)
        trans = np.column_stack((x, y, np.zeros(len(x))))
        points_W = np.einsum("nij,nj->ni", R, points_B) + trans

        result = {}
        for pole_id in np.unique(pole_ids):
            pmask = pole_ids == pole_id
            result[int(pole_id)] = points_W[pmask].mean(axis=0)

        return result

    def mean_speed(segment):
        t0, t1 = log.segment(segment)
        odom_t = np.asarray(log.odom["t"], dtype=float)
        mask = (odom_t >= t0) & (odom_t <= t1)

        if np.count_nonzero(mask) < 2:
            raise ValueError(f"Không đủ mẫu odom trong đoạn {segment}.")

        x = np.asarray(log.odom["x"], dtype=float)[mask]
        y = np.asarray(log.odom["y"], dtype=float)[mask]
        t = odom_t[mask]

        distance = np.hypot(x[-1] - x[0], y[-1] - y[0])
        duration = t[-1] - t[0]

        if duration <= 0:
            raise ValueError(f"Thời lượng đoạn {segment} không hợp lệ.")

        return float(distance / duration)

    centers = {
        name: centers_in_segment(name)
        for name in ("S0", "S1", "S2")
    }

    def displacement(segment):
        common = sorted(set(centers["S0"]) & set(centers[segment]))
        if not common:
            raise ValueError(f"Không có cọc chung giữa S0 và {segment}.")

        dx = [
            centers[segment][pole_id][0] - centers["S0"][pole_id][0]
            for pole_id in common
        ]
        return float(np.mean(dx))

    dx_s1 = displacement("S1")
    dx_s2 = displacement("S2")
    v_s1 = mean_speed("S1")
    v_s2 = mean_speed("S2")

    if abs(dx_s2) < 1e-12:
        ratio = float("nan")
    else:
        ratio = float(dx_s1 / dx_s2)

    return {
        "dx_S1_m": dx_s1,
        "dx_S2_m": dx_s2,
        "v_S1": v_s1,
        "v_S2": v_s2,
        "ratio": ratio,
        "tau_S1_ms": float((tau + dx_s1 / v_s1) * 1000.0),
        "tau_S2_ms": float((tau + dx_s2 / v_s2) * 1000.0),
    }


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Deskew một vòng quét về hệ B tại thời điểm t0."""
    points_L = np.asarray(points_L, dtype=float)
    t_rel = np.asarray(t_rel, dtype=float).reshape(-1)

    if points_L.ndim != 2 or points_L.shape[1] != 3:
        raise ValueError("points_L phải có shape (N, 3).")
    if len(points_L) != len(t_rel):
        raise ValueError("points_L và t_rel phải có cùng số phần tử.")
    if len(points_L) == 0:
        return np.empty((0, 3), dtype=float)

    # Thời điểm đo từng điểm.
    t_point = float(t0) + t_rel

    # {L} -> {B} tại thời điểm đo.
    points_B = frames.transform(calib["T_B_L"], points_L)

    # {B}(t_point) -> {W}.
    x, y, yaw = interp_pose(t_point, odom)
    R = lib_rot_z_batch(yaw)
    trans = np.column_stack((x, y, np.zeros(len(x))))
    points_W = np.einsum("nij,nj->ni", R, points_B) + trans

    # {W} -> {B}(t0).
    x0, y0, yaw0 = interp_pose(float(t0), odom)
    R0 = lib_rot_z_batch([float(yaw0)])[0]
    trans0 = np.array([float(x0), float(y0), 0.0])

    points_B_t0 = (points_W - trans0) @ R0
    return points_B_t0

# ---------------------------------------------------------------- cho sẵn
def camera_time(cam: dict) -> np.ndarray:
    """Timestamp dùng để ghép số đo camera: thời điểm đo (giữa phơi sáng), không phải lúc nhận (slide 43). (cho sẵn)"""
    return cam["t_meas"]


def lib_rot_z_batch(yaw) -> np.ndarray:
    """(N, 3, 3) ma trận xoay quanh z cho từng góc. (cho sẵn)"""
    yaw = np.atleast_1d(np.asarray(yaw, float))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.zeros((yaw.size, 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
    return R


def pair_frames(log, calib: dict, segment: str) -> dict:
    """Ghép mỗi phát hiện camera trong đoạn với tâm cùng cọc ở vòng quét có (scan_stamp + t_rel) gần t_cam nhất.

    Trả dict: c_L (N, 3), t_point_raw = scan_stamp + t_rel (N,), t_cam (N,), uv_cam (N, 2). Cache trong log.cache.
    """
    key = ("pairs", segment, calib["pole_radius"], id(camera_time))
    if key in log.cache:
        return log.cache[key]
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    cam = log.camera
    tc = camera_time(cam)
    m = (tc >= t0) & (tc <= t1)
    rows = {"c_L": [], "t_point_raw": [], "t_cam": [], "uv_cam": []}
    for k in np.flatnonzero(m):
        idx = np.flatnonzero(cen["pole_id"] == cam["pole_id"][k])
        if idx.size == 0:
            continue
        j = idx[np.argmin(np.abs(t_raw[idx] - tc[k]))]
        if abs(t_raw[j] - tc[k]) > 0.1:
            continue
        rows["c_L"].append(cen["c_L"][j])
        rows["t_point_raw"].append(t_raw[j])
        rows["t_cam"].append(tc[k])
        rows["uv_cam"].append([cam["u"][k], cam["v"][k]])
    out = {k: np.asarray(v, float) for k, v in rows.items()}
    log.cache[key] = out
    return out


def tau_cost(log, calib: dict, tau: float, segment: str) -> tuple[float, int]:
    """RMS pixel (px) giữa LiDAR (đưa về mốc ảnh bằng pose nội suy) và camera trên một đoạn, với tau cho trước.
    Trả (rms, số cặp)."""
    p = pair_frames(log, calib, segment)
    if len(p["t_cam"]) == 0:
        return float("nan"), 0
    uv = project_center_at_camera_time(p["c_L"], p["t_point_raw"] - tau, p["t_cam"], calib, log.odom)
    d = np.sum((uv - p["uv_cam"]) ** 2, axis=1)
    d = d[np.isfinite(d)]
    return float(np.sqrt(np.mean(d))), int(d.size)


def deskew_report(log, calib: dict, tau: float, segment: str = "S3") -> dict:
    """Độ thẳng của tường (RMS khoảng cách tới đường thẳng fit, m) trước và sau deskew, trung vị trên các vòng quét."""
    t0, t1 = log.segment(segment)
    L = log.lidar
    before, after = [], []
    for s in np.flatnonzero((L["scan_stamp"] - tau >= t0) & (L["scan_stamp"] - tau + 0.1 <= t1)):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        naive = frames.transform(calib["T_B_L"], P[:, :3])
        fixed = deskew_scan(P[:, :3], P[:, 3], L["scan_stamp"][s] - tau, calib, log.odom)
        before.append(line_rms(naive[:, :2]))
        after.append(line_rms(fixed[:, :2]))
    return {"segment": segment, "n_scans": len(before),
            "wall_rms_before_m": float(np.median(before)) if before else float("nan"),
            "wall_rms_after_m": float(np.median(after)) if after else float("nan")}
