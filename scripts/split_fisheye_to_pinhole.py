#!/usr/bin/env python3
"""Split fisheye tex images into three overlapping pinhole views."""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path

import cv2
import numpy as np


def read_params(path: Path) -> np.ndarray:
    for line in path.read_text(encoding="ascii").splitlines():
        if line.lower().startswith("params"):
            values = [float(value) for value in line.split("=", 1)[1].split()]
            if len(values) == 8:
                return np.asarray(values, dtype=np.float64)
    raise ValueError(f"expected 8 fisheye parameters in {path}")


def write_camera(path: Path, focal: float, size: int, source: str) -> None:
    path.write_text(
        "model = pinhole\n"
        f"params = {focal:.17g} {focal:.17g} {size / 2:.17g} {size / 2:.17g}\n"
        f"source = {source}\n",
        encoding="ascii",
        newline="\n",
    )


def rotate_pose(path: Path, yaw_deg: float, output: Path) -> None:
    pose = np.loadtxt(path, dtype=np.float64)
    if pose.shape == (4, 4):
        pose = pose[:3, :]
    if pose.shape != (3, 4):
        raise ValueError(f"expected 3x4 pose in {path}, got {pose.shape}")
    angle = np.deg2rad(yaw_deg)
    rotation = np.array(
        [[np.cos(angle), 0.0, np.sin(angle)],
         [0.0, 1.0, 0.0],
         [-np.sin(angle), 0.0, np.cos(angle)]],
        dtype=np.float64,
    )
    transformed = pose.copy()
    transformed[:3, :3] = rotation @ pose[:3, :3]
    transformed[:, 3] = rotation @ pose[:, 3]
    np.savetxt(output, transformed, fmt="%.17g")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--count", type=int, default=100)
    parser.add_argument("--size", type=int, default=960)
    parser.add_argument("--focal", type=float, default=600.0)
    args = parser.parse_args()
    if args.count <= 0 or args.size <= 0 or args.focal <= 0:
        raise ValueError("count, size, and focal must be positive")

    source = args.input.resolve()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    source_params = {
        "cam0": read_params(source / "camera_cam0.txt"),
        "cam1": read_params(source / "camera_cam1.txt"),
    }
    views = {"left": -60.0, "center": 0.0, "right": 60.0}
    view_dirs = {name: output / name for name in views}
    for directory in view_dirs.values():
        directory.mkdir(parents=True, exist_ok=True)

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
        params = source_params[camera_name]
        K = np.array(
            [[params[0], 0.0, params[2]], [0.0, params[1], params[3]], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        D = params[4:].reshape(4, 1)
        new_K = np.array(
            [[args.focal, 0.0, args.size / 2],
             [0.0, args.focal, args.size / 2],
             [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        row_views: list[np.ndarray] = []
        for view_name, yaw in views.items():
            angle = np.deg2rad(yaw)
            rectify = np.array(
                [[np.cos(angle), 0.0, np.sin(angle)],
                 [0.0, 1.0, 0.0],
                 [-np.sin(angle), 0.0, np.cos(angle)]],
                dtype=np.float64,
            )
            map_x, map_y = cv2.fisheye.initUndistortRectifyMap(
                K, D, rectify, new_K, (args.size, args.size), cv2.CV_32FC1
            )
            undistorted = cv2.remap(
                image, map_x, map_y, interpolation=cv2.INTER_LINEAR,
                borderMode=cv2.BORDER_CONSTANT
            )
            cv2.imwrite(
                str(view_dirs[view_name] / image_path.name),
                undistorted,
                [cv2.IMWRITE_JPEG_QUALITY, 98],
            )
            rotate_pose(source / f"rt_{index}.txt", yaw, view_dirs[view_name] / f"rt_{index}.txt")
            write_camera(
                view_dirs[view_name] / f"cam_{index}.txt",
                args.focal,
                args.size,
                f"three-view pinhole from {camera_name} yaw={yaw:g}",
            )
            if index == 0:
                row_views.append(undistorted)
        if row_views:
            comparison_rows.append(np.hstack(row_views))

    for view_name in views:
        write_camera(view_dirs[view_name] / "camera.txt", args.focal, args.size,
                     f"three-view pinhole {view_name}")
        (view_dirs[view_name] / "dataset_info.txt").write_text(
            f"source = {source}\ncount = {len(selected)}\nview = {view_name}\n"
            f"yaw_degrees = {views[view_name]:g}\nsize = {args.size}\n"
            f"focal = {args.focal:g}\nmesh = none\npose_convention = Tcw\n",
            encoding="ascii",
            newline="\n",
        )
    if comparison_rows:
        comparison = cv2.vconcat(comparison_rows)
        cv2.imwrite(str(output / "comparison_three_pinhole_views.jpg"), comparison,
                    [cv2.IMWRITE_JPEG_QUALITY, 95])
    print(f"generated {len(selected)} images x {len(views)} pinhole views in {output}")
    print(f"comparison: {output / 'comparison_three_pinhole_views.jpg'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
