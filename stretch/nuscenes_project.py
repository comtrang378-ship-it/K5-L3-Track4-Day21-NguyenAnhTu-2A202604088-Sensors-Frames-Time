"""ST1: project nuScenes-mini LIDAR_TOP points into CAM_FRONT twice.

Install optional packages and download/extract the licensed nuScenes v1.0-mini
dataset separately, then run:
    python stretch/nuscenes_project.py --dataroot data/nuscenes --samples 10

The downloaded dataset is not copied into this repository. Results are written
to results/stretch_ST1.json and results/stretch_ST1.png.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def _transform(T: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Apply a 4x4 transform to N row-vector 3D points."""
    return points @ T[:3, :3].T + T[:3, 3]


def _project(points_C: np.ndarray, intrinsic: np.ndarray,
             width: int, height: int) -> tuple[np.ndarray, np.ndarray]:
    z = points_C[:, 2]
    valid = np.isfinite(z) & (z > 0.1)
    uv = np.full((len(points_C), 2), np.nan, dtype=float)
    uv[valid, 0] = (intrinsic[0, 0] * points_C[valid, 0] / z[valid]
                    + intrinsic[0, 2])
    uv[valid, 1] = (intrinsic[1, 1] * points_C[valid, 1] / z[valid]
                    + intrinsic[1, 2])
    valid &= (uv[:, 0] >= 0) & (uv[:, 0] < width)
    valid &= (uv[:, 1] >= 0) & (uv[:, 1] < height)
    return uv, valid


def _pose_matrix(record: dict, transform_matrix) -> np.ndarray:
    from pyquaternion import Quaternion
    return transform_matrix(record["translation"], Quaternion(record["rotation"]))


def run_experiment(dataroot: str | Path, n_samples: int = 10) -> dict:
    try:
        from nuscenes.nuscenes import NuScenes
        from nuscenes.utils.data_classes import LidarPointCloud
        from nuscenes.utils.geometry_utils import transform_matrix
        from pyquaternion import Quaternion
    except ImportError as exc:
        raise RuntimeError(
            "ST1 cần nuscenes-devkit và pyquaternion. Cài theo docs/STRETCH.md "
            "trong môi trường ảo, rồi chạy lại."
        ) from exc

    root = Path(dataroot).expanduser().resolve()
    if not (root / "v1.0-mini").is_dir():
        raise FileNotFoundError(
            f"Không thấy {root / 'v1.0-mini'}. Tải và giải nén nuScenes v1.0-mini "
            "theo giấy phép của nuScenes trước khi chạy ST1."
        )
    nusc = NuScenes(version="v1.0-mini", dataroot=str(root), verbose=False)
    if not nusc.scene:
        raise ValueError("Không tìm thấy scene trong metadata v1.0-mini")

    # Use consecutive samples from one scene to get a meaningful speed trend.
    sample_records = []
    token = nusc.scene[0]["first_sample_token"]
    while token and len(sample_records) < n_samples:
        sample = nusc.get("sample", token)
        sample_records.append(sample)
        token = sample["next"]
    if len(sample_records) < 2:
        raise ValueError("Cần ít nhất hai consecutive nuScenes samples")

    rows = []
    for sample in sample_records:
        lidar = nusc.get("sample_data", sample["data"]["LIDAR_TOP"])
        camera = nusc.get("sample_data", sample["data"]["CAM_FRONT"])
        lidar_calib = nusc.get("calibrated_sensor", lidar["calibrated_sensor_token"])
        camera_calib = nusc.get("calibrated_sensor", camera["calibrated_sensor_token"])
        lidar_pose = nusc.get("ego_pose", lidar["ego_pose_token"])
        camera_pose = nusc.get("ego_pose", camera["ego_pose_token"])

        cloud = LidarPointCloud.from_file(str(root / lidar["filename"]))
        points_L = cloud.points[:3, :].T
        T_E_L = transform_matrix(lidar_calib["translation"],
                                 Quaternion(lidar_calib["rotation"]))
        T_G_E_L = _pose_matrix(lidar_pose, transform_matrix)
        T_G_E_C = _pose_matrix(camera_pose, transform_matrix)
        T_C_E = transform_matrix(camera_calib["translation"],
                                 Quaternion(camera_calib["rotation"]), inverse=True)

        # (a) Treat both sensors as if the ego vehicle had the LiDAR-time pose.
        points_C_no_motion = _transform(T_C_E @ T_E_L, points_L)
        # (b) Move the points through global coordinates into the camera-time ego pose.
        points_C_motion = _transform(
            T_C_E @ np.linalg.inv(T_G_E_C) @ T_G_E_L @ T_E_L,
            points_L,
        )
        K = np.asarray(camera_calib["camera_intrinsic"], dtype=float)
        uv_a, valid_a = _project(points_C_no_motion, K, camera["width"], camera["height"])
        uv_b, valid_b = _project(points_C_motion, K, camera["width"], camera["height"])
        valid = valid_a & valid_b
        if not np.any(valid):
            raise ValueError(f"Sample {sample['token']} không có điểm chung nhìn thấy trong ảnh")
        delta = np.linalg.norm(uv_a[valid] - uv_b[valid], axis=1)

        # Estimate translational speed from adjacent LiDAR ego poses.
        prev_token, next_token = lidar["prev"], lidar["next"]
        neighbors = [lidar]
        if prev_token:
            neighbors.insert(0, nusc.get("sample_data", prev_token))
        if next_token:
            neighbors.append(nusc.get("sample_data", next_token))
        poses = [nusc.get("ego_pose", rec["ego_pose_token"]) for rec in neighbors]
        if len(poses) >= 2:
            seconds = (neighbors[-1]["timestamp"] - neighbors[0]["timestamp"]) / 1e6
            distance = np.linalg.norm(np.asarray(poses[-1]["translation"])
                                      - np.asarray(poses[0]["translation"]))
            speed = float(distance / seconds) if seconds > 0 else float("nan")
        else:
            speed = float("nan")

        rows.append({
            "sample_token": sample["token"],
            "lidar_timestamp_s": float(lidar["timestamp"] / 1e6),
            "camera_timestamp_s": float(camera["timestamp"] / 1e6),
            "speed_m_s": speed,
            "n_points_visible_both": int(np.count_nonzero(valid)),
            "median_pixel_shift": float(np.median(delta)),
            "p95_pixel_shift": float(np.percentile(delta, 95)),
        })

    speeds = np.asarray([r["speed_m_s"] for r in rows], float)
    shifts = np.asarray([r["median_pixel_shift"] for r in rows], float)
    finite = np.isfinite(speeds) & np.isfinite(shifts)
    if np.count_nonzero(finite) < 2:
        raise ValueError("Không đủ sample có tốc độ hợp lệ để vẽ độ dịch theo tốc độ")
    corr = float(np.corrcoef(speeds[finite], shifts[finite])[0, 1])
    return {
        "dataset": "nuScenes v1.0-mini",
        "scene_token": nusc.scene[0]["token"],
        "n_samples": len(rows),
        "comparison": "LiDAR-time ego pose vs camera-time ego pose",
        "median_pixel_shift_over_samples": float(np.median(shifts)),
        "speed_shift_correlation": corr,
        "samples": rows,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataroot", default=str(ROOT / "data" / "nuscenes"),
                        help="nuScenes extraction root containing v1.0-mini/")
    parser.add_argument("--samples", type=int, default=10)
    args = parser.parse_args()
    if args.samples < 2:
        parser.error("--samples phải từ 2 trở lên")

    result = run_experiment(args.dataroot, args.samples)
    out_dir = ROOT / "results"
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "stretch_ST1.json").write_text(
        json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    speeds = [row["speed_m_s"] for row in result["samples"]]
    shifts = [row["median_pixel_shift"] for row in result["samples"]]
    fig, ax = plt.subplots(figsize=(7, 4.5))
    ax.scatter(speeds, shifts, c=np.arange(len(speeds)), cmap="viridis", s=55)
    ax.set(xlabel="Tốc độ xe (m/s)", ylabel="Median chênh lệch chiếu (pixel)",
           title="ST1 · Ảnh hưởng bù ego-motion trên nuScenes-mini")
    ax.grid(True, alpha=0.25)
    fig.tight_layout()
    fig.savefig(out_dir / "stretch_ST1.png", dpi=150)
    plt.close(fig)
    print(f"Median shift = {result['median_pixel_shift_over_samples']:.2f} px; "
          f"corr(speed, shift) = {result['speed_shift_correlation']:.3f}")
    print(f"Đã ghi {out_dir / 'stretch_ST1.json'} và stretch_ST1.png")


if __name__ == "__main__":
    main()
