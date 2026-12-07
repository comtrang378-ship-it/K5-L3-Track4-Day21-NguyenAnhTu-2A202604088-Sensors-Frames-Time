"""ST3: demonstrate how chessboard image coverage affects focal calibration.

Uses only NumPy and Matplotlib and generates a deterministic synthetic data
set, so it can run in the lab virtual environment:
    python stretch/calib_coverage.py

Writes results/stretch_ST3.json and results/stretch_ST3.png.
"""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def _rotation(rx: float, ry: float, rz: float) -> np.ndarray:
    cx, sx = np.cos(rx), np.sin(rx)
    cy, sy = np.cos(ry), np.sin(ry)
    cz, sz = np.cos(rz), np.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _homography(board_xy: np.ndarray, image_uv: np.ndarray) -> np.ndarray:
    rows = []
    for (x, y), (u, v) in zip(board_xy, image_uv):
        rows.append([-x, -y, -1, 0, 0, 0, u * x, u * y, u])
        rows.append([0, 0, 0, -x, -y, -1, v * x, v * y, v])
    _, _, vt = np.linalg.svd(np.asarray(rows, float), full_matrices=False)
    H = vt[-1].reshape(3, 3)
    return H / H[2, 2]


def _v(H: np.ndarray, i: int, j: int) -> np.ndarray:
    a, b = H[:, i], H[:, j]
    return np.array([
        a[0] * b[0], a[0] * b[1] + a[1] * b[0], a[1] * b[1],
        a[2] * b[0] + a[0] * b[2], a[2] * b[1] + a[1] * b[2],
        a[2] * b[2],
    ])


def _estimate_intrinsics(homographies: list[np.ndarray]) -> np.ndarray:
    """Zhang's planar calibration constraints; returns a 3x3 intrinsic K."""
    rows = []
    for H in homographies:
        rows.extend((_v(H, 0, 1), _v(H, 0, 0) - _v(H, 1, 1)))
    _, _, vt = np.linalg.svd(np.asarray(rows), full_matrices=False)
    b = vt[-1]
    if b[0] < 0:
        b = -b
    b11, b12, b22, b13, b23, b33 = b
    denominator = b11 * b22 - b12 * b12
    if b11 <= 0 or denominator <= 0:
        raise ValueError("Không suy ra được ma trận nội tại hợp lệ từ các pose này")
    cy = (b12 * b13 - b11 * b23) / denominator
    lam = b33 - (b13 * b13 + cy * (b12 * b13 - b11 * b23)) / b11
    fx = np.sqrt(lam / b11)
    fy = np.sqrt(lam * b11 / denominator)
    skew = -b12 * fx * fx * fy / lam
    cx = skew * cy / fy - b13 * fx * fx / lam
    return np.array([[fx, skew, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])


def _pose_from_homography(H: np.ndarray, K: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    A = np.linalg.solve(K, H)
    scale = 2.0 / (np.linalg.norm(A[:, 0]) + np.linalg.norm(A[:, 1]))
    r1, r2 = A[:, 0] * scale, A[:, 1] * scale
    r3 = np.cross(r1, r2)
    R = np.column_stack((r1, r2, r3))
    U, _, Vt = np.linalg.svd(R)
    R = U @ np.diag([1.0, 1.0, np.linalg.det(U @ Vt)]) @ Vt
    return R, A[:, 2] * scale


def _project(K: np.ndarray, R: np.ndarray, t: np.ndarray,
             board_xy: np.ndarray) -> np.ndarray:
    P = (R[:, :2] @ board_xy.T).T + t
    return np.column_stack((
        K[0, 0] * P[:, 0] / P[:, 2] + K[0, 2],
        K[1, 1] * P[:, 1] / P[:, 2] + K[1, 2],
    ))


def _make_views(kind: str, rng: np.random.Generator, K_true: np.ndarray,
                board_xy: np.ndarray, n_views: int = 15) -> dict:
    homographies, detections, centers = [], [], []
    for _ in range(n_views):
        if kind == "center_only":
            # Similar, nearly frontal views near the principal point make f
            # and per-view depth weakly distinguishable.
            rx, ry, rz = rng.uniform(-0.025, 0.025, 3)
            uc = 800 + rng.uniform(-20, 20)
            vc = 450 + rng.uniform(-15, 15)
            z = rng.uniform(7.5, 8.5)
        else:
            rx, ry, rz = rng.uniform(-0.35, 0.35, 3)
            uc = rng.uniform(250, 1350)
            vc = rng.uniform(150, 750)
            z = rng.uniform(5.0, 9.0)
        R = _rotation(rx, ry, rz)
        t = np.array([(uc - K_true[0, 2]) * z / K_true[0, 0],
                      (vc - K_true[1, 2]) * z / K_true[1, 1], z])
        uv = _project(K_true, R, t, board_xy)
        uv += rng.normal(0.0, 0.2, uv.shape)
        H = _homography(board_xy, uv)
        homographies.append(H)
        detections.append(uv)
        centers.append(uv.mean(axis=0))

    K_est = _estimate_intrinsics(homographies)
    sq_errors = []
    for H, observed in zip(homographies, detections):
        R, t = _pose_from_homography(H, K_est)
        predicted = _project(K_est, R, t, board_xy)
        sq_errors.extend(np.sum((predicted - observed) ** 2, axis=1))
    return {
        "K": K_est,
        "centers": np.asarray(centers),
        "reprojection_rms_px": float(np.sqrt(np.mean(sq_errors))),
    }


def run_experiment(seed: int = 20261207) -> dict:
    rng = np.random.default_rng(seed)
    width, height = 1600, 900
    K_true = np.array([[1000.0, 0.0, 800.0],
                       [0.0, 980.0, 450.0],
                       [0.0, 0.0, 1.0]])
    board_xy = np.array([[x * 0.12, y * 0.12]
                         for y in range(7) for x in range(9)], dtype=float)
    center = _make_views("center_only", rng, K_true, board_xy)
    spread = _make_views("spread", rng, K_true, board_xy)

    def summarize(group: dict) -> dict:
        K = group["K"]
        return {
            "n_views": int(len(group["centers"])),
            "mean_board_center_px": group["centers"].mean(axis=0).tolist(),
            "intrinsics_estimate": K.tolist(),
            "fx_estimate_px": float(K[0, 0]),
            "fy_estimate_px": float(K[1, 1]),
            "fx_error_pct": float(100.0 * (K[0, 0] - K_true[0, 0]) / K_true[0, 0]),
            "reprojection_rms_px": group["reprojection_rms_px"],
        }

    return {
        "method": "synthetic_planar_chessboard_zhang_calibration",
        "seed": seed,
        "image_size_px": [width, height],
        "board_inner_corners": [9, 7],
        "square_size_m": 0.12,
        "corner_noise_sigma_px": 0.2,
        "ground_truth_intrinsics": K_true.tolist(),
        "center_only": summarize(center),
        "spread_across_image": summarize(spread),
        "interpretation": (
            "Near-frontal center-only views can have low reprojection error while focal length is poorly constrained; "
            "varied tilts and image coverage constrain intrinsics better."
        ),
        "_plot_centers": {
            "center_only": center["centers"].tolist(),
            "spread_across_image": spread["centers"].tolist(),
        },
    }


def main() -> None:
    result = run_experiment()
    root = Path(__file__).resolve().parents[1]
    out_dir = root / "results"
    out_dir.mkdir(parents=True, exist_ok=True)
    plot_centers = result.pop("_plot_centers")
    (out_dir / "stretch_ST3.json").write_text(
        json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8"
    )

    fig, axes = plt.subplots(1, 2, figsize=(11, 4.7))
    colors = {"center_only": "tab:orange", "spread_across_image": "tab:blue"}
    titles = {"center_only": "Bàn cờ gần giữa ảnh", "spread_across_image": "Bàn cờ phủ đều ảnh"}
    for ax, key in zip(axes, colors):
        pts = np.asarray(plot_centers[key])
        ax.scatter(pts[:, 0], pts[:, 1], c=colors[key], s=32)
        ax.set_xlim(0, 1600)
        ax.set_ylim(900, 0)
        ax.set_aspect("equal")
        ax.set_title(titles[key])
        ax.set_xlabel("u (pixel)")
        ax.set_ylabel("v (pixel)")
        ax.grid(True, alpha=0.2)
    fig.suptitle("ST3 · Độ phủ ảnh và khả năng ước lượng tiêu cự")
    fig.tight_layout()
    fig.savefig(out_dir / "stretch_ST3.png", dpi=150)
    plt.close(fig)
    for key in ("center_only", "spread_across_image"):
        row = result[key]
        print(f"{key}: fx={row['fx_estimate_px']:.1f} px "
              f"(error={row['fx_error_pct']:+.2f}%), RMS={row['reprojection_rms_px']:.3f} px")
    print(f"Đã ghi {out_dir / 'stretch_ST3.json'} và stretch_ST3.png")


if __name__ == "__main__":
    main()
