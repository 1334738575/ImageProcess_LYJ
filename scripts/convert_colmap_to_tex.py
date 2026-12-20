#!/usr/bin/env python3
"""Convert a COLMAP stereo sparse model to the project's mesh-free tex layout."""

from __future__ import annotations

import argparse
import re
import shutil
from pathlib import Path

from parse_colmap_calibration import read_cameras, read_images


def write_camera(path: Path, model: str, params: tuple[float, ...], camera_id: int) -> None:
    # The C++ loader accepts the generic fisheye model with the four distortion
    # coefficients produced by COLMAP's OPENCV_FISHEYE camera model.
    path.write_text(
        f"model = fisheye\n"
        f"params = {' '.join(f'{value:.17g}' for value in params)}\n"
        f"source = COLMAP {model} camera_id={camera_id}\n",
        encoding="ascii",
        newline="\n",
    )


def write_pose(path: Path, qvec: tuple[float, ...], tvec: tuple[float, ...]) -> None:
    qw, qx, qy, qz = qvec
    rotation = (
        (1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)),
        (2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)),
        (2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)),
    )
    path.write_text(
        "\n".join(
            " ".join(f"{value:.17g}" for value in (*row, translation))
            for row, translation in zip(rotation, tvec)
        )
        + "\n",
        encoding="ascii",
        newline="\n",
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="COLMAP dataset root")
    parser.add_argument("--output", type=Path, required=True, help="tex-format output directory")
    parser.add_argument("--copy-images", action="store_true", help="copy source JPEG files")
    args = parser.parse_args()

    root = args.input.resolve()
    sparse = root / "sparse" / "0"
    image_root = root / "images"
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)

    cameras = read_cameras(sparse / "cameras.bin")
    records = read_images(sparse / "images.bin")
    pattern = re.compile(r"^(cam[^/]+)/frame_(\d+)\.jpg$", re.IGNORECASE)
    ordered = []
    for name, camera_id, qvec, tvec in records:
        normalized = name.replace("\\", "/")
        match = pattern.match(normalized)
        if match is None:
            raise ValueError(f"unsupported COLMAP image name: {name}")
        camera_name, source_frame = match.groups()
        ordered.append((int(source_frame), camera_name, name, camera_id, qvec, tvec))
    ordered.sort(key=lambda item: (item[0], item[1]))

    camera_names = sorted({item[1] for item in ordered})
    if not camera_names:
        raise ValueError("COLMAP model contains no camera images")
    for camera_name in camera_names:
        camera_ids = {item[3] for item in ordered if item[1] == camera_name}
        if len(camera_ids) != 1:
            raise ValueError(f"{camera_name} contains multiple camera ids: {camera_ids}")
        camera_id = next(iter(camera_ids))
        model, _, _, params = cameras[camera_id]
        write_camera(output / f"camera_{camera_name}.txt", model, params, camera_id)

    manifest = ["output_frame source_frame source_camera source_image camera_id"]
    for output_frame, (source_frame, camera_name, name, camera_id, qvec, tvec) in enumerate(ordered):
        source = image_root / Path(name.replace("\\", "/"))
        destination = output / f"{output_frame}.jpg"
        if args.copy_images:
            if not source.is_file():
                raise FileNotFoundError(source)
            shutil.copy2(source, destination)
        write_pose(output / f"rt_{output_frame}.txt", qvec, tvec)
        model, _, _, params = cameras[camera_id]
        write_camera(output / f"cam_{output_frame}.txt", model, params, camera_id)
        manifest.append(f"{output_frame} {source_frame} {camera_name} {name} {camera_id}")

    # Keep cam_0.txt as the default camera file expected by main.cpp. It is
    # also the exact per-frame calibration for output frame 0 (cam0).
    first_model, _, _, first_params = cameras[ordered[0][3]]
    write_camera(output / "cam_0.txt", first_model, first_params, ordered[0][3])
    (output / "manifest.txt").write_text(
        "\n".join(manifest) + "\n", encoding="utf-8", newline="\n"
    )
    (output / "dataset_info.txt").write_text(
        "source = COLMAP\n"
        "mesh = none\n"
        f"frames = {len(ordered)}\n"
        f"source_frames = {len({item[0] for item in ordered})}\n"
        f"cameras = {', '.join(camera_names)}\n"
        "pose_convention = COLMAP world-to-camera (Tcw)\n",
        encoding="ascii",
        newline="\n",
    )
    print(f"converted {len(ordered)} images to {output}")
    print(f"source cameras: {', '.join(camera_names)}; mesh: none")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
