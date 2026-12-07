"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    t0, t1 = log.segment(segment)
    L = log.lidar
    scans = (L["scan_stamp"] >= t0) & (L["scan_stamp"] <= t1)
    centers = scan_centers(L, float(calib["pole_radius"]))
    keep = scans[centers["scan_id"]]

    # A LiDAR pole can occur in many scans. Average its fitted centers over
    # the static segment; camera detections are averaged independently.
    lidar_by_id = {}
    for pole_id in np.unique(centers["pole_id"][keep]):
        mask = keep & (centers["pole_id"] == pole_id)
        lidar_by_id[int(pole_id)] = centers["c_L"][mask].mean(axis=0)

    C = log.camera
    camera_mask = (C["t_meas"] >= t0) & (C["t_meas"] <= t1)
    cam_by_id = {}
    for pole_id in np.unique(C["pole_id"][camera_mask]):
        mask = camera_mask & (C["pole_id"] == pole_id)
        cam_by_id[int(pole_id)] = np.array([C["u"][mask].mean(), C["v"][mask].mean()])

    ids = np.array(sorted(lidar_by_id.keys() & cam_by_id.keys()), dtype=int)
    if ids.size == 0:
        raise ValueError(f"Không có cọc chung giữa LiDAR và camera trong đoạn {segment}")

    c_L = np.stack([lidar_by_id[int(i)] for i in ids])
    uv_cam = np.stack([cam_by_id[int(i)] for i in ids])
    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    c_C = frames.transform(T_C_L, c_L)
    uv_hat, valid = camera.project(calib["K"], c_C)
    valid &= np.all(np.isfinite(uv_cam), axis=1)
    if not np.all(valid):
        ids, c_L, uv_cam, c_C, uv_hat = (a[valid] for a in (ids, c_L, uv_cam, c_C, uv_hat))
    if ids.size == 0:
        raise ValueError(f"Không có cọc nằm trước camera trong đoạn {segment}")

    return {"pole_id": ids, "Z": c_C[:, 2], "du": uv_hat[:, 0] - uv_cam[:, 0],
            "dv": uv_hat[:, 1] - uv_cam[:, 1], "c_L": c_L, "uv_cam": uv_cam}


def classify_offset(Z, du, f: float) -> dict:
    """Fit du = a + b/Z để phân loại lệch xoay và tịnh tiến."""
    Z = np.asarray(Z, dtype=float).reshape(-1)
    du = np.asarray(du, dtype=float).reshape(-1)

    if Z.shape != du.shape:
        raise ValueError("Z và du phải có cùng số phần tử")

    # Chỉ giữ dữ liệu hợp lệ
    valid = (
        np.isfinite(Z)
        & np.isfinite(du)
        & (Z > 0)
    )
    Z = Z[valid]
    du = du[valid]

    # Cần ít nhất hai khoảng cách khác nhau
    if len(np.unique(Z)) < 2:
        raise ValueError("Cần ít nhất 2 khoảng cách Z khác nhau")

    if not np.isfinite(f) or f == 0:
        raise ValueError("f phải là số hữu hạn và khác 0")

    # Mô hình: du = a + b/Z
    A = np.column_stack((
        np.ones(len(Z)),
        1.0 / Z
    ))

    a, b = np.linalg.lstsq(A, du, rcond=None)[0]

    theta_deg = float(np.degrees(np.arctan(a / f)))
    d_m = float(b / f)

    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a) < 1.0:
        kind = "translation"
    else:
        kind = "both"

    return {
        "a_px": float(a),
        "b_px_m": float(b),
        "theta_deg": theta_deg,
        "d_m": d_m,
        "kind": kind,
    }


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    residual = pole_residuals(log, calib, "S0")
    if init is None:
        init = classify_offset(residual["Z"], residual["du"], calib["K"][0, 0])
    theta0 = float(init["theta_deg"])
    d0 = float(init["d_m"])
    if not np.isfinite(theta0) or not np.isfinite(d0):
        raise ValueError("init phải chứa theta_deg và d_m hữu hạn")

    c_L = residual["c_L"]
    uv_cam = residual["uv_cam"]
    R_old = np.asarray(calib["T_B_L"], dtype=float)[:3, :3]
    t_old = np.asarray(calib["T_B_L"], dtype=float)[:3, 3]

    def candidate(theta_deg, d_m):
        updated = dict(calib)
        updated["T_B_L"] = frames.make_T(
            frames.rot_z(np.radians(theta_deg)) @ R_old,
            t_old + np.array([0.0, d_m, 0.0]),
        )
        return updated

    def rms(theta_deg, d_m):
        trial = candidate(theta_deg, d_m)
        T_C_L = frames.lidar_to_camera_T(trial["T_B_L"], trial["T_B_C"])
        projected, valid = camera.project(trial["K"], frames.transform(T_C_L, c_L))
        valid &= np.all(np.isfinite(uv_cam), axis=1)
        if not np.any(valid):
            return float("inf")
        delta = projected[valid] - uv_cam[valid]
        return float(np.sqrt(np.mean(np.sum(delta * delta, axis=1))))

    rms_before = rms(0.0, 0.0)
    theta_grid = np.linspace(theta0 - span_deg, theta0 + span_deg, 31)
    d_grid = np.linspace(d0 - span_m, d0 + span_m, 31)

    def best_on_grid(thetas, ds):
        best = (float("inf"), theta0, d0)
        for theta in thetas:
            for d in ds:
                score = rms(theta, d)
                if score < best[0]:
                    best = (score, float(theta), float(d))
        return best

    _, theta_best, d_best = best_on_grid(theta_grid, d_grid)
    theta_step = (theta_grid[1] - theta_grid[0]) / 10.0
    d_step = (d_grid[1] - d_grid[0]) / 10.0
    fine_theta = theta_best + (np.arange(31) - 15) * theta_step
    fine_d = d_best + (np.arange(31) - 15) * d_step
    rms_after, theta_best, d_best = best_on_grid(fine_theta, fine_d)

    updated = candidate(theta_best, d_best)
    info = {"theta_deg": theta_best, "d_m": d_best,
            "rms_before_px": rms_before, "rms_after_px": rms_after}
    return updated, info
