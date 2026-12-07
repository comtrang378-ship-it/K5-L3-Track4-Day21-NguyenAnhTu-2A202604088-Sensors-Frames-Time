"""CP3 · Hệ toạ độ (slide 27–36, 40).

Ký hiệu: T_a_b (4×4) đổi toạ độ của một điểm từ hệ b sang hệ a: p_a = R·p_b + t.
{W} thế giới, {B} đế robot (x ra trước, y sang trái, z lên), {L} LiDAR, {C} camera (optical).
"""
from __future__ import annotations

import numpy as np


def make_T(R, t) -> np.ndarray:
    """Ghép R (3×3) và t (3,) thành T (4×4), hàng cuối [0 0 0 1]."""
    R = np.asarray(R, dtype=float)
    t = np.asarray(t, dtype=float).reshape(-1)

    if R.shape != (3, 3):
        raise ValueError("R phải có shape (3, 3)")
    if t.shape != (3,):
        raise ValueError("t phải có 3 phần tử")

    T = np.eye(4, dtype=float)
    T[:3, :3] = R
    T[:3, 3] = t
    return T




def rot_z(psi) -> np.ndarray:
    """Ma trận xoay 3×3 quanh trục z một góc psi (rad)."""
    c = np.cos(psi)
    s = np.sin(psi)

    return np.array([
        [c, -s, 0.0],
        [s,  c, 0.0],
        [0.0, 0.0, 1.0]
    ], dtype=float)


def inv_T(T) -> np.ndarray:
    """Nghịch đảo phép biến đổi cứng bằng công thức [Rᵀ, −Rᵀt]."""
    T = np.asarray(T, dtype=float)

    if T.shape != (4, 4):
        raise ValueError("T phải có shape (4, 4)")

    R = T[:3, :3]
    t = T[:3, 3]

    R_inv = R.T
    t_inv = -R_inv @ t

    return make_T(R_inv, t_inv)



def lidar_to_camera_T(T_B_L, T_B_C) -> np.ndarray:
    """ᶜT_L = (ᴮT_C)⁻¹ · ᴮT_L: đưa điểm từ {L} sang {C}."""
    return chain(inv_T(T_B_C), T_B_L)



# ---------------------------------------------------------------- cho sẵn
def chain(*Ts) -> np.ndarray:
    """Nhân các phép biến đổi theo đúng thứ tự truyền vào: chain(A, B, C) = A @ B @ C (slide 33). (cho sẵn)"""
    out = np.eye(4)
    for T in Ts:
        out = out @ np.asarray(T, float)
    return out


def transform(T, P) -> np.ndarray:
    """Áp T (4×4) lên các điểm P (N, 3). (cho sẵn)"""
    P = np.atleast_2d(np.asarray(P, float))
    T = np.asarray(T, float)
    return P @ T[:3, :3].T + T[:3, 3]


def R_B_from_C() -> np.ndarray:
    """Ma trận xoay đổi trục {C} optical → {B} body (slide 29): x_B = z_C, y_B = −x_C, z_B = −y_C. (cho sẵn)"""
    return np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
