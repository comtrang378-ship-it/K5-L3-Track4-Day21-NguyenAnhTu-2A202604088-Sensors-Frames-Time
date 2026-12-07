"""CP2 · Camera → pixel (slide 15–26).

Hệ camera {C} theo quy ước optical: x sang phải, y xuống, z ra trước.
K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]. Mảng điểm có dạng (N, 3), mảng pixel (N, 2).
"""
from __future__ import annotations

import numpy as np


def normalize(K, uv) -> np.ndarray:
    """Pixel (N, 2) → toạ độ chuẩn hoá (N, 2): x = (u - cx) / fx, y = (v - cy) / fy. (cho sẵn)"""
    uv = np.atleast_2d(np.asarray(uv, float))
    K = np.asarray(K, float)
    x = (uv[:, 0] - K[0, 2]) / K[0, 0]
    y = (uv[:, 1] - K[1, 2]) / K[1, 1]
    return np.column_stack([x, y])


def project(K, P_C):
    """Chiếu điểm 3D trong {C} lên ảnh.

    Trả về:
        uv: (N, 2), pixel. Điểm không hợp lệ có uv = NaN.
        valid: (N,), True khi Z > 0.
    """
    K = np.asarray(K, dtype=float)
    P_C = np.atleast_2d(np.asarray(P_C, dtype=float))

    Z = P_C[:, 2]
    valid = Z > 0

    uv = np.full((len(P_C), 2), np.nan, dtype=float)

    if np.any(valid):
        x = P_C[valid, 0] / Z[valid]
        y = P_C[valid, 1] / Z[valid]

        uv[valid, 0] = K[0, 0] * x + K[0, 2]
        uv[valid, 1] = K[1, 1] * y + K[1, 2]

    return uv, valid

def backproject(K, uv, Z) -> np.ndarray:
    """Pixel + độ sâu Z → điểm (N, 3) trong {C}."""
    uv = np.atleast_2d(np.asarray(uv, dtype=float))
    Z = np.asarray(Z, dtype=float)

    xy = normalize(K, uv)

    # Cho phép Z là scalar hoặc một giá trị cho mỗi pixel
    Z = np.broadcast_to(Z, (len(uv),))

    X = xy[:, 0] * Z
    Y = xy[:, 1] * Z

    return np.column_stack((X, Y, Z))


def ray(K, uv) -> np.ndarray:
    """Tính tia đơn vị (N, 3) đi qua tâm chiếu và pixel."""
    uv = np.atleast_2d(np.asarray(uv, dtype=float))

    xy = normalize(K, uv)

    # Tia chưa chuẩn hoá: (x, y, 1)
    rays = np.column_stack((
        xy[:, 0],
        xy[:, 1],
        np.ones(len(xy))
    ))

    # Chuẩn hoá về vector đơn vị
    norms = np.linalg.norm(rays, axis=1, keepdims=True)

    return rays / norms


def depth_from_ground(K, v, h) -> np.ndarray:
    """Tính độ sâu Z của điểm chạm đất.

    Z = fy * h / (v - cy).
    NaN khi v <= cy.
    """
    K = np.asarray(K, dtype=float)
    v = np.asarray(v, dtype=float)

    fy = K[1, 1]
    cy = K[1, 2]

    denominator = v - cy

    # Khởi tạo NaN cho điểm ở trên hoặc đúng đường chân trời
    Z = np.full(np.shape(denominator), np.nan, dtype=float)

    valid = denominator > 0
    Z[valid] = fy * h / denominator[valid]

    return Z


def reprojection_rmse(uv, uv_hat) -> float:
    """Tính RMSE tái chiếu, bỏ qua các cặp chứa NaN."""
    uv = np.atleast_2d(np.asarray(uv, dtype=float))
    uv_hat = np.atleast_2d(np.asarray(uv_hat, dtype=float))

    if uv.shape != uv_hat.shape:
        raise ValueError("uv và uv_hat phải có cùng shape")

    # Chỉ giữ các cặp có đủ hai toạ độ hữu hạn
    valid = np.all(np.isfinite(uv), axis=1) & np.all(
        np.isfinite(uv_hat), axis=1
    )

    if not np.any(valid):
        return float("nan")

    diff = uv[valid] - uv_hat[valid]

    # Sai số Euclidean bình phương cho từng điểm
    squared_errors = np.sum(diff ** 2, axis=1)

    return float(np.sqrt(np.mean(squared_errors)))


# ---------------------------------------------------------------- cho sẵn
def height_px(f, H, Z):
    """Chiều cao trong ảnh (px) của vật cao H (m) ở khoảng cách Z (m): h = f·H/Z (slide 20)."""
    return f * np.asarray(H, float) / np.asarray(Z, float)


def distort(xy, k1, k2=0.0) -> np.ndarray:
    """Biến dạng xuyên tâm trên toạ độ chuẩn hoá: (1 + k1·r² + k2·r⁴)·(x, y) (slide 24)."""
    xy = np.atleast_2d(np.asarray(xy, float))
    r2 = np.sum(xy ** 2, axis=1, keepdims=True)
    return (1 + k1 * r2 + k2 * r2 ** 2) * xy
