#!/usr/bin/env python3
"""Prepare a small TUM VI fisheye sequence for sparse_reconstruction.

The TUM VI room1_512_16 sequence contains calibrated equidistant fisheye
images and mocap ground truth. This converter keeps one camera, samples a
small number of frames, and writes the file layout consumed by sparse_reconstruction.

Dependencies: numpy and opencv-python.
"""

from __future__ import annotations

import argparse
import csv
import re
from pathlib import Path

try:
    import cv2
    import numpy as np
    import yaml
except ModuleNotFoundError:
    cv2 = None
    np = None
    yaml = None


def _array(text: str, key: str, count: int | None = None) -> np.ndarray:
    match = re.search(r"^\s*" + re.escape(key) + r"\s*:\s*\[([^\]]+)\]", text, re.MULTILINE)
    if match is None:
        raise ValueError(f"missing {key} in sensor.yaml")
    values = np.fromstring(match.group(1), sep=",")
    if count is not None and values.size != count:
        raise ValueError(f"{key} must contain {count} values, got {values.size}")
    return values


def read_camera_yaml(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    text = path.read_text(encoding="utf-8")
    intrinsics = _array(text, "intrinsics", 4)
    distortion = _array(text, "distortion_coefficients", 4)
    extrinsic_match = re.search(r"T_BS\s*:.*?^\s*data\s*:\s*\[([^\]]+)\]", text, re.MULTILINE | re.DOTALL)
    if extrinsic_match is None:
        extrinsic = np.eye(4, dtype=np.float64)
    else:
        values = np.fromstring(extrinsic_match.group(1), sep=",")
        if values.size != 16:
            raise ValueError("T_BS.data must contain 16 values")
        extrinsic = values.reshape(4, 4)
    return intrinsics, distortion, extrinsic


def project_rotation(rotation: np.ndarray) -> np.ndarray:
    """Return the closest proper rotation matrix in Frobenius norm."""
    u, _, vt = np.linalg.svd(np.asarray(rotation, dtype=np.float64))
    projected = u @ vt
    if np.linalg.det(projected) < 0.0:
        u[:, -1] *= -1.0
        projected = u @ vt
    return projected


def invert_rigid(transform: np.ndarray) -> np.ndarray:
    result = np.eye(4, dtype=np.float64)
    rotation = project_rotation(transform[:3, :3])
    result[:3, :3] = rotation.T
    result[:3, 3] = -rotation.T @ transform[:3, 3]
    return result


def read_camchain_yaml(path: Path, camera: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    if camera not in config:
        raise ValueError(f"missing {camera} in {path}")
    values = config[camera]
    intrinsics = np.asarray(values["intrinsics"], dtype=np.float64)
    distortion = np.asarray(values["distortion_coeffs"], dtype=np.float64)
    if intrinsics.size != 4 or distortion.size != 4:
        raise ValueError("TUM VI camchain must contain four intrinsics and four distortion coefficients")
    t_cam_imu = np.asarray(values["T_cam_imu"], dtype=np.float64)
    if t_cam_imu.shape != (4, 4):
        raise ValueError("T_cam_imu must be a 4x4 matrix")
    # camchain stores IMU-to-camera. The composition below needs camera-to-IMU.
    t_imu_cam = invert_rigid(t_cam_imu)
    return intrinsics, distortion, t_imu_cam


def read_camera_data(path: Path) -> list[tuple[int, Path]]:
    rows: list[tuple[int, Path]] = []
    with path.open(newline="", encoding="utf-8") as handle:
        for row in csv.reader(line for line in handle if not line.startswith("#")):
            if len(row) < 2:
                continue
            try:
                timestamp = int(row[0])
            except ValueError:
                continue
            rows.append((timestamp, Path(row[1])))
    return rows


def read_groundtruth(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    timestamps: list[int] = []
    positions: list[np.ndarray] = []
    quaternions: list[np.ndarray] = []
    with path.open(newline="", encoding="utf-8") as handle:
        for row in csv.reader(line for line in handle if not line.startswith("#")):
            if len(row) < 8:
                continue
            try:
                timestamp = int(row[0])
                position = np.asarray([float(v) for v in row[1:4]], dtype=np.float64)
                qw, qx, qy, qz = [float(v) for v in row[4:8]]
            except ValueError:
                continue
            norm = np.linalg.norm([qw, qx, qy, qz])
            if norm < 1e-12:
                continue
            qw, qx, qy, qz = np.asarray([qw, qx, qy, qz]) / norm
            timestamps.append(timestamp)
            positions.append(position)
            quaternions.append(np.asarray([qw, qx, qy, qz], dtype=np.float64))
    if not timestamps:
        raise ValueError(f"no ground truth rows found in {path}")
    return (np.asarray(timestamps, dtype=np.int64),
            np.asarray(positions, dtype=np.float64),
            np.asarray(quaternions, dtype=np.float64))


def quaternion_to_rotation(quaternion: np.ndarray) -> np.ndarray:
    qw, qx, qy, qz = quaternion / np.linalg.norm(quaternion)
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ], dtype=np.float64)


def slerp(left: np.ndarray, right: np.ndarray, alpha: float) -> np.ndarray:
    dot = float(np.dot(left, right))
    if dot < 0.0:
        right = -right
        dot = -dot
    dot = float(np.clip(dot, -1.0, 1.0))
    if dot > 0.9995:
        result = left + alpha * (right - left)
        return result / np.linalg.norm(result)
    angle = np.arccos(dot)
    scale = np.sin(angle)
    return (np.sin((1.0 - alpha) * angle) / scale * left +
            np.sin(alpha * angle) / scale * right)


def interpolate_pose(timestamp: int, timestamps: np.ndarray, positions: np.ndarray,
                     quaternions: np.ndarray, max_delta_ns: int) -> np.ndarray:
    right = int(np.searchsorted(timestamps, timestamp, side="left"))
    if right <= 0:
        left = right = 0
    elif right >= len(timestamps):
        left = right = len(timestamps) - 1
    else:
        left = right - 1
    nearest_delta = min(abs(int(timestamps[left]) - timestamp),
                        abs(int(timestamps[right]) - timestamp))
    if nearest_delta > max_delta_ns:
        raise ValueError("camera and ground-truth timestamps are too far apart")
    if left == right:
        alpha = 0.0
    else:
        alpha = ((timestamp - int(timestamps[left])) /
                 (int(timestamps[right]) - int(timestamps[left])))
    position = (1.0 - alpha) * positions[left] + alpha * positions[right]
    quaternion = slerp(quaternions[left], quaternions[right], alpha)
    pose = np.eye(4, dtype=np.float64)
    pose[:3, :3] = quaternion_to_rotation(quaternion)
    pose[:3, 3] = position
    return pose


def write_pose(path: Path, twc: np.ndarray) -> None:
    tcw = invert_rigid(twc)
    with path.open("w", encoding="ascii", newline="\n") as handle:
        for row in tcw[:3, :]:
            handle.write(" ".join(f"{value:.17g}" for value in row) + "\n")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="extracted TUM VI sequence directory")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--camera", default="cam0", choices=("cam0", "cam1"))
    parser.add_argument("--max-frames", type=int, default=120)
    parser.add_argument("--stride", type=int, default=5)
    parser.add_argument("--start-index", type=int, default=0,
                        help="first frame in the strided sequence (use 20 for room1 motion)")
    parser.add_argument("--max-time-offset-ms", type=float, default=10.0)
    args = parser.parse_args()
    if cv2 is None or np is None or yaml is None:
        parser.error("conversion requires numpy, opencv-python, and PyYAML")

    root = args.input.resolve()
    cam_dir = root / "mav0" / args.camera
    image_dir = cam_dir / "data"
    camera_yaml = cam_dir / "sensor.yaml"
    camchain_yaml = root / "dso" / "camchain.yaml"
    camera_csv = cam_dir / "data.csv"
    gt_candidates = [root / "mav0" / "mocap0" / "data.csv", root / "mav0" / "state_groundtruth_estimate0" / "data.csv"]
    gt_path = next((path for path in gt_candidates if path.exists()), None)
    if (not image_dir.is_dir() or not camera_csv.exists() or gt_path is None or
            (not camera_yaml.exists() and not camchain_yaml.exists())):
        raise FileNotFoundError("expected camera images/index, calibration, and mocap/state ground truth")

    if camera_yaml.exists():
        intrinsics, distortion, t_bs = read_camera_yaml(camera_yaml)
    else:
        intrinsics, distortion, t_bs = read_camchain_yaml(camchain_yaml, args.camera)
    camera_rows = read_camera_data(camera_csv)
    gt_timestamps, gt_positions, gt_quaternions = read_groundtruth(gt_path)
    sampled = camera_rows[:: max(1, args.stride)]
    start_index = max(0, args.start_index)
    selected = sampled[start_index:start_index + max(0, args.max_frames)]
    if not selected:
        raise ValueError("no camera frames selected")

    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / "cam_0.txt").open("w", encoding="ascii", newline="\n") as handle:
        handle.write("# TUM VI equidistant fisheye calibration\n")
        values = " ".join(f"{value:.17g}" for value in np.r_[intrinsics, distortion])
        handle.write("model = fisheye\n")
        handle.write(f"camera_params = {values}\n")
        handle.write(f"source = TUM VI room1_512_16 {args.camera}\n")

    max_delta_ns = int(args.max_time_offset_ms * 1e6)
    manifest_rows = []
    output_poses: list[np.ndarray] = []
    for output_id, (timestamp, relative_image) in enumerate(selected):
        image_path = image_dir / relative_image
        image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        if image is None:
            raise FileNotFoundError(image_path)
        if not cv2.imwrite(str(args.output / f"{output_id}.jpg"), image, [cv2.IMWRITE_JPEG_QUALITY, 95]):
            raise IOError(f"failed to write frame {output_id}")
        twb = interpolate_pose(timestamp, gt_timestamps, gt_positions,
                               gt_quaternions, max_delta_ns)
        # T_BS maps camera coordinates to the body/IMU frame.
        twc = twb @ t_bs
        write_pose(args.output / f"rt_{output_id}.txt", twc)
        output_poses.append(invert_rigid(twc))
        manifest_rows.append((output_id, timestamp, relative_image.as_posix()))

    with (args.output / "groundtruth.csv").open("w", encoding="ascii", newline="\n") as handle:
        handle.write("frame_id,timestamp_ns,image\n")
        for row in manifest_rows:
            handle.write(f"{row[0]},{row[1]},{row[2]}\n")
    with (args.output / "globalPoses_groundtruth.txt").open(
            "w", encoding="ascii", newline="\n") as handle:
        handle.write(f"FrameSize {len(output_poses)}\n")
        for frame_id, tcw in enumerate(output_poses):
            handle.write(f"id {frame_id}\nR\n")
            for row in tcw[:3, :3]:
                handle.write(" ".join(f"{value:.17g}" for value in row) + "\n")
            handle.write("t\n")
            for value in tcw[:3, 3]:
                handle.write(f"{value:.17g}\n")
    print(f"wrote {len(manifest_rows)} frames to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
