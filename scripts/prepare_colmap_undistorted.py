#!/usr/bin/env python3
"""Prepare COLMAP undistorted images and poses for sparse_reconstruction."""

from __future__ import annotations

import argparse
import shutil
import struct
from pathlib import Path

import cv2


CAMERA_MODELS = {
    0: ("SIMPLE_PINHOLE", 3), 1: ("PINHOLE", 4), 2: ("SIMPLE_RADIAL", 4),
    3: ("RADIAL", 5), 4: ("OPENCV", 8), 5: ("OPENCV_FISHEYE", 8),
    6: ("FULL_OPENCV", 12), 7: ("FOV", 5), 8: ("SIMPLE_RADIAL_FISHEYE", 4),
    9: ("RADIAL_FISHEYE", 5), 10: ("THIN_PRISM_FISHEYE", 12),
}


def read_cameras(path: Path) -> dict[int, tuple[str, int, int, tuple[float, ...]]]:
    data = path.read_bytes()
    offset = 0
    count = struct.unpack_from("<Q", data, offset)[0]
    offset += 8
    cameras = {}
    for _ in range(count):
        camera_id, model_id = struct.unpack_from("<ii", data, offset)
        offset += 8
        width, height = struct.unpack_from("<QQ", data, offset)
        offset += 16
        model, parameter_count = CAMERA_MODELS[model_id]
        params = struct.unpack_from(f"<{parameter_count}d", data, offset)
        offset += 8 * parameter_count
        cameras[camera_id] = (model, width, height, params)
    return cameras


def read_images(path: Path) -> list[tuple[str, int, tuple[float, ...], tuple[float, ...]]]:
    data = path.read_bytes()
    offset = 0
    count = struct.unpack_from("<Q", data, offset)[0]
    offset += 8
    images = []
    for _ in range(count):
        _, = struct.unpack_from("<i", data, offset)
        offset += 4
        qvec = struct.unpack_from("<4d", data, offset)
        offset += 32
        tvec = struct.unpack_from("<3d", data, offset)
        offset += 24
        camera_id, = struct.unpack_from("<i", data, offset)
        offset += 4
        end = data.index(b"\x00", offset)
        name = data[offset:end].decode("utf-8")
        offset = end + 1
        point_count, = struct.unpack_from("<Q", data, offset)
        offset += 8 + point_count * 24
        images.append((name, camera_id, qvec, tvec))
    return images


def qvec_to_rotation(q: tuple[float, ...]) -> tuple[tuple[float, ...], ...]:
    qw, qx, qy, qz = q
    return (
        (1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)),
        (2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)),
        (2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)),
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="meetingroom root")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--camera", default="cam1")
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--max-frames", type=int, default=0)
    args = parser.parse_args()
    root = args.input.resolve()
    image_dir = root / "model_undistorted" / "images" / args.camera
    sparse_dir = root / "model_undistorted" / "sparse" / "0"
    if not image_dir.is_dir():
        raise FileNotFoundError(image_dir)
    cameras = read_cameras(sparse_dir / "cameras.bin")
    records = [record for record in read_images(sparse_dir / "images.bin")
               if record[0].replace("\\", "/").startswith(args.camera + "/")]
    records.sort(key=lambda record: record[0])
    records = records[::max(1, args.stride)]
    if args.max_frames > 0:
        records = records[:args.max_frames]
    if not records:
        raise RuntimeError("no matching COLMAP images")
    camera_ids = {record[1] for record in records}
    if len(camera_ids) != 1:
        raise RuntimeError(f"expected one camera, got {camera_ids}")
    model, width, height, params = cameras[records[0][1]]
    if model != "PINHOLE" or len(params) != 4:
        raise RuntimeError(f"expected undistorted PINHOLE camera, got {model} {params}")
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "cam_0.txt").write_text(
        "model = pinhole\n" +
        "params = " + " ".join(f"{value:.17g}" for value in params) + "\n" +
        f"source = MeetingRoom model_undistorted {args.camera}\n", encoding="ascii")
    for frame_id, (name, _, qvec, tvec) in enumerate(records):
        source = root / "model_undistorted" / "images" / name.replace("/", "\\").split("\\", 1)[1]
        if not source.exists():
            source = image_dir / Path(name).name
        image = cv2.imread(str(source), cv2.IMREAD_COLOR)
        if image is None or image.shape[1] != width or image.shape[0] != height:
            raise RuntimeError(f"failed to read {source} at expected size {width}x{height}")
        if not cv2.imwrite(str(args.output / f"{frame_id}.jpg"), image,
                           [cv2.IMWRITE_JPEG_QUALITY, 98]):
            raise RuntimeError(f"failed to write frame {frame_id}")
        rotation = qvec_to_rotation(qvec)
        with (args.output / f"rt_{frame_id}.txt").open("w", encoding="ascii", newline="\n") as handle:
            for row, translation in zip(rotation, tvec):
                handle.write(" ".join(f"{value:.17g}" for value in (*row, translation)) + "\n")
    (args.output / "manifest.txt").write_text(
        "# frame_id image_name width height\n" +
        "\n".join(f"{i} {name} {width} {height}" for i, (name, *_rest) in enumerate(records)) + "\n",
        encoding="utf-8")
    print(f"prepared {len(records)} {args.camera} frames at {width}x{height} in {args.output}")
    print("camera params:", " ".join(f"{value:.9g}" for value in params))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
