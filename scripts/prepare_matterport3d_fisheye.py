#!/usr/bin/env python3
"""Prepare a small Matterport3D skybox scene as shared-model fisheye frames.

Matterport exports six 1024x1024 skybox faces per viewpoint.  This converter
stitches them to an equirectangular panorama, renders a 180 degree
equidistant fisheye image, and writes the file layout consumed by
``sparse_reconstruction``.
"""

from __future__ import annotations

import argparse
import re
import shutil
from pathlib import Path

import cv2
import numpy as np
import py360convert


def read_pose(path: Path) -> np.ndarray:
    values = np.fromstring(path.read_text(encoding="utf-8"), sep=" ")
    if values.size < 16:
        raise ValueError(f"invalid pose: {path}")
    return values[:16].reshape(4, 4)


def order_viewpoints_by_pose(ids: list[str], pose_dir: Path) -> list[str]:
    """Order viewpoints along a spatially continuous nearest-neighbor path."""
    if len(ids) < 2:
        return ids
    positions = []
    for viewpoint in ids:
        pose = read_pose(pose_dir / f"{viewpoint}_pose_0_1.txt")
        positions.append(pose[:3, 3])
    positions = np.asarray(positions, dtype=np.float64)
    remaining = set(range(len(ids)))
    current = 0
    ordered = []
    while remaining:
        ordered.append(ids[current])
        remaining.remove(current)
        if not remaining:
            break
        candidates = np.fromiter(remaining, dtype=np.int64)
        current = int(candidates[np.argmin(np.linalg.norm(
            positions[candidates] - positions[current], axis=1))])
    return ordered


def render_fisheye(panorama: np.ndarray, size: int, focal: float) -> np.ndarray:
    h, w = panorama.shape[:2]
    yy, xx = np.indices((size, size), dtype=np.float64)
    cx = (size - 1.0) * 0.5
    cy = (size - 1.0) * 0.5
    dx = xx - cx
    dy = yy - cy
    radius = np.hypot(dx, dy)
    valid = radius <= focal * (np.pi * 0.5)
    theta = radius / focal
    sin_theta = np.sin(theta)
    cos_theta = np.cos(theta)
    inv_radius = np.divide(1.0, radius, out=np.zeros_like(radius), where=radius > 1e-12)
    ray_x = dx * inv_radius * sin_theta
    ray_y = dy * inv_radius * sin_theta
    ray_z = cos_theta
    longitude = np.arctan2(ray_x, ray_z)
    latitude = np.arcsin(np.clip(ray_y, -1.0, 1.0))
    map_x = ((longitude / (2.0 * np.pi) + 0.5) * w).astype(np.float32)
    map_y = ((latitude / np.pi + 0.5) * h).astype(np.float32)
    map_x %= float(w)
    output = cv2.remap(panorama, map_x, map_y, cv2.INTER_LINEAR,
                       borderMode=cv2.BORDER_CONSTANT)
    output[~valid] = 0
    return output


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--max-frames", type=int, default=12)
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--size", type=int, default=512)
    parser.add_argument("--order", choices=("pose-nearest", "lexical"), default="pose-nearest",
                        help="viewpoint order; pose-nearest keeps adjacent frames spatially continuous")
    args = parser.parse_args()

    skybox_dir = args.input / "matterport_skybox_images"
    pose_dir = args.input / "matterport_camera_poses"
    mesh_dir = args.input / "matterport_mesh"
    pattern = re.compile(r"^(.+)_skybox([0-5])_sami\.jpg$")
    groups: dict[str, dict[int, Path]] = {}
    for path in skybox_dir.glob("*_skybox[0-5]_sami.jpg"):
        match = pattern.match(path.name)
        if match:
            groups.setdefault(match.group(1), {})[int(match.group(2))] = path
    ids = sorted(key for key, faces in groups.items() if len(faces) == 6)
    if args.order == "pose-nearest":
        ids = order_viewpoints_by_pose(ids, pose_dir)
    ids = ids[:: max(1, args.stride)]
    if args.max_frames > 0:
        ids = ids[: args.max_frames]
    if not ids:
        raise RuntimeError("no complete Matterport skybox groups found")

    args.output.mkdir(parents=True, exist_ok=True)
    focal = (args.size - 1.0) / np.pi
    cx = cy = (args.size - 1.0) * 0.5
    (args.output / "cam_0.txt").write_text(
        f"model = fisheye\nparams = {focal:.17g} {focal:.17g} "
        f"{cx:.17g} {cy:.17g} 0 0 0 0\n",
        encoding="utf-8",
    )

    for frame_id, viewpoint in enumerate(ids):
        faces = [cv2.imread(str(groups[viewpoint][i]), cv2.IMREAD_COLOR)
                 for i in range(6)]
        if any(face is None or face.shape[0] != face.shape[1] for face in faces):
            raise RuntimeError(f"invalid skybox faces for {viewpoint}")
        # Matterport order is ceiling, front, right, back, left, floor.
        panorama = py360convert.c2e(
            {"F": faces[1], "R": faces[2], "B": faces[3], "L": faces[4],
             "U": faces[0], "D": faces[5]},
            h=faces[0].shape[0] * 2, w=faces[0].shape[0] * 4,
            mode="bilinear", cube_format="dict")
        image = render_fisheye(panorama, args.size, focal)
        if not cv2.imwrite(str(args.output / f"{frame_id}.jpg"), image):
            raise RuntimeError(f"failed to write frame {frame_id}")

        # pose_0_1 is the front skybox face.  Matterport stores camera-to-world;
        # the reconstruction code consumes world-to-camera.
        twc = read_pose(pose_dir / f"{viewpoint}_pose_0_1.txt")
        tcw = np.linalg.inv(twc)
        np.savetxt(args.output / f"rt_{frame_id}.txt", tcw[:3], fmt="%.17g")

    obj = next(mesh_dir.rglob("*.obj"), None)
    if obj is None:
        raise RuntimeError("Matterport mesh OBJ not found")
    shutil.copy2(obj, args.output / "1.obj")
    print(f"prepared {len(ids)} frames in {args.output}")
    print(f"fisheye model: fx=fy={focal:.9g}, cx=cy={cx:.9g}, k1..k4=0")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
