#!/usr/bin/env python3
"""Undistort a subset of a tex-format dataset with per-frame fisheye cameras."""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path

import cv2
import numpy as np


def read_params(path: Path) -> np.ndarray:
    values: list[float] = []
    for line in path.read_text(encoding="ascii").splitlines():
        if line.lower().startswith("params"):
            values = [float(value) for value in line.split("=", 1)[1].split()]
            break
    if len(values) != 8:
        raise ValueError(f"expected 8 fisheye parameters in {path}")
    return np.asarray(values, dtype=np.float64)


def write_pinhole_camera(path: Path, matrix: np.ndarray, source: str) -> None:
    params = (matrix[0, 0], matrix[1, 1], matrix[0, 2], matrix[1, 2])
    path.write_text(
        "model = pinhole\n"
        f"params = {' '.join(f'{value:.17g}' for value in params)}\n"
        f"source = {source}\n",
        encoding="ascii",
        newline="\n",
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--count", type=int, default=100)
    parser.add_argument("--balance", type=float, default=0.0,
                        help="0 crops invalid borders; 1 keeps the widest FOV")
    args = parser.parse_args()
    if args.count <= 0:
        raise ValueError("--count must be positive")
    if not 0.0 <= args.balance <= 1.0:
        raise ValueError("--balance must be between 0 and 1")

    source = args.input.resolve()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    camera_params = {
        "cam0": read_params(source / "camera_cam0.txt"),
        "cam1": read_params(source / "camera_cam1.txt"),
    }
    new_camera_matrices: dict[str, np.ndarray] = {}
    selected = sorted(source.glob("*.jpg"), key=lambda path: int(path.stem))[:args.count]
    if len(selected) != args.count:
        raise ValueError(f"found only {len(selected)} numbered JPEG images in {source}")

    comparison_rows: list[np.ndarray] = []
    for index, image_path in enumerate(selected):
        image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        if image is None:
            raise RuntimeError(f"failed to read {image_path}")
        height, width = image.shape[:2]
        camera_name = "cam0" if index % 2 == 0 else "cam1"
        params = camera_params[camera_name]
        K = np.array(
            [[params[0], 0.0, params[2]], [0.0, params[1], params[3]], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        D = params[4:].reshape(4, 1)
        new_K = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
            K, D, (width, height), np.eye(3), balance=args.balance
        )
        undistorted = cv2.fisheye.undistortImage(
            image, K, D, Knew=new_K, new_size=(width, height)
        )
        cv2.imwrite(str(output / image_path.name), undistorted, [cv2.IMWRITE_JPEG_QUALITY, 98])
        shutil.copy2(source / f"rt_{index}.txt", output / f"rt_{index}.txt")
        write_pinhole_camera(output / f"cam_{index}.txt", new_K, f"undistorted from {camera_name}")
        new_camera_matrices[camera_name] = new_K

        if index % 20 == 0:
            left = cv2.resize(image, (480, 480), interpolation=cv2.INTER_AREA)
            right = cv2.resize(undistorted, (480, 480), interpolation=cv2.INTER_AREA)
            comparison_rows.append(np.hstack((left, right)))

    if comparison_rows:
        comparison = np.vstack(comparison_rows)
        cv2.imwrite(str(output / "comparison_original_left_undistorted_right.jpg"), comparison,
                    [cv2.IMWRITE_JPEG_QUALITY, 95])
    for camera_name, matrix in new_camera_matrices.items():
        write_pinhole_camera(
            output / f"camera_{camera_name}.txt", matrix, f"undistorted COLMAP {camera_name}"
        )
    (output / "undistort_info.txt").write_text(
        f"source = {source}\ncount = {len(selected)}\n"
        f"balance = {args.balance}\nleft = original\nright = undistorted\n",
        encoding="ascii",
        newline="\n",
    )
    print(f"undistorted {len(selected)} images into {output}")
    print(f"comparison: {output / 'comparison_original_left_undistorted_right.jpg'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
