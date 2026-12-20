#!/usr/bin/env python3
"""Export a COLMAP rig model as paired stereo calibration files."""

from __future__ import annotations

import argparse
import json
import re
from pathlib import Path
from typing import Any

from parse_colmap_calibration import (
    read_cameras,
    read_frames,
    read_images_detailed,
    read_rigs,
    rigid_inverse,
    rigid_matrix,
    rigid_multiply,
)


def matrix_error(a: list[list[float]], b: list[list[float]]) -> float:
    return max(abs(a[row][column] - b[row][column]) for row in range(3) for column in range(4))


def write_pose6(path: Path, matrix: list[list[float]]) -> None:
    """Write three rotation rows followed by the three translation values."""
    lines = [
        " ".join(f"{matrix[row][column]:.17g}" for column in range(3))
        for row in range(3)
    ]
    lines.extend(f"{matrix[row][3]:.17g}" for row in range(3))
    path.write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")


def natural_key(value: str) -> list[int | str]:
    return [int(part) if part.isdigit() else part.lower() for part in re.split(r"(\d+)", value)]


def image_prefix(record: dict[str, Any]) -> str:
    return record["name"].replace("\\", "/").split("/", 1)[0]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="COLMAP dataset root")
    parser.add_argument("--output", type=Path, required=True, help="output root")
    parser.add_argument("--left", default="cam0", help="left image directory/prefix")
    parser.add_argument("--right", default="cam1", help="right image directory/prefix")
    args = parser.parse_args()

    root = args.input.resolve()
    output = args.output.resolve()
    sparse = root / "sparse" / "0"
    cameras = read_cameras(sparse / "cameras.bin")
    images = read_images_detailed(sparse / "images.bin")
    rigs = read_rigs(sparse / "rigs.bin")
    frames = read_frames(sparse / "frames.bin")
    images_by_id = {int(record["image_id"]): record for record in images}

    grouped: dict[str, list[dict[str, Any]]] = {}
    for record in images:
        grouped.setdefault(image_prefix(record), []).append(record)
    for requested in (args.left, args.right):
        if requested not in grouped:
            raise ValueError(f"image prefix {requested!r} was not found")

    left_camera_ids = {int(record["camera_id"]) for record in grouped[args.left]}
    right_camera_ids = {int(record["camera_id"]) for record in grouped[args.right]}
    if len(left_camera_ids) != 1 or len(right_camera_ids) != 1:
        raise ValueError("each stereo side must use exactly one COLMAP camera")
    left_camera_id = next(iter(left_camera_ids))
    right_camera_id = next(iter(right_camera_ids))

    matching_rigs = [
        rig for rig in rigs
        if {left_camera_id, right_camera_id}.issubset(
            {int(sensor["id"]) for sensor in rig["sensors"] if int(sensor["type"]) == 0}
        )
    ]
    if len(matching_rigs) != 1:
        raise ValueError(f"expected one rig containing cameras {left_camera_id} and {right_camera_id}")
    rig = matching_rigs[0]
    sensors = {int(sensor["id"]): sensor for sensor in rig["sensors"]}
    left_from_rig = rigid_matrix(sensors[left_camera_id]["qvec"], sensors[left_camera_id]["tvec"])
    right_from_rig = rigid_matrix(sensors[right_camera_id]["qvec"], sensors[right_camera_id]["tvec"])
    # p_left = T_lr * p_right.
    left_from_right = rigid_multiply(left_from_rig, rigid_inverse(right_from_rig))

    pairs: list[dict[str, Any]] = []
    for frame in frames:
        if int(frame["rig_id"]) != int(rig["rig_id"]):
            continue
        frame_images = [
            images_by_id[int(item["data_id"])]
            for item in frame["data"]
            if int(item["data_id"]) in images_by_id
        ]
        left_records = [record for record in frame_images if image_prefix(record) == args.left]
        right_records = [record for record in frame_images if image_prefix(record) == args.right]
        if not left_records and not right_records:
            continue
        if len(left_records) != 1 or len(right_records) != 1:
            raise ValueError(f"COLMAP frame {frame['frame_id']} is not a complete stereo pair")
        left_record, right_record = left_records[0], right_records[0]
        left_name = left_record["name"].replace("\\", "/")
        right_name = right_record["name"].replace("\\", "/")
        if Path(left_name).name != Path(right_name).name:
            raise ValueError(f"stereo names do not match: {left_name} versus {right_name}")

        rig_from_world = rigid_matrix(frame["qvec"], frame["tvec"])
        left_from_world = rigid_multiply(left_from_rig, rig_from_world)
        right_from_world = rigid_multiply(right_from_rig, rig_from_world)
        left_actual = rigid_matrix(left_record["qvec"], left_record["tvec"])
        right_actual = rigid_matrix(right_record["qvec"], right_record["tvec"])
        pairs.append({
            "colmap_frame_id": int(frame["frame_id"]),
            "left": left_name,
            "right": right_name,
            "left_from_world": left_from_world,
            "left_error": matrix_error(left_from_world, left_actual),
            "right_error": matrix_error(right_from_world, right_actual),
        })

    pairs.sort(key=lambda pair: natural_key(Path(pair["left"]).name))
    expected_left = len(grouped[args.left])
    expected_right = len(grouped[args.right])
    if len(pairs) != expected_left or len(pairs) != expected_right:
        raise ValueError(
            f"paired {len(pairs)} frames, but found {expected_left} left and {expected_right} right images"
        )

    tcws_dir = output / "Tcws"
    cams_dir = output / "cams"
    tcws_dir.mkdir(parents=True, exist_ok=True)
    cams_dir.mkdir(parents=True, exist_ok=True)
    for frame_index, pair in enumerate(pairs):
        write_pose6(tcws_dir / f"tcw_{frame_index}.txt", pair["left_from_world"])
    write_pose6(output / "Tlr.txt", left_from_right)

    camera_metadata = []
    for output_id, (side, camera_id) in enumerate(
        (("left", left_camera_id), ("right", right_camera_id))
    ):
        model, width, height, params = cameras[camera_id]
        if model != "OPENCV_FISHEYE" or len(params) != 8:
            raise ValueError(f"camera {camera_id} uses unsupported stereo export model {model}")
        camera_lines = [
            f"{params[0]:.17g} {params[1]:.17g}",
            f"{params[2]:.17g} {params[3]:.17g}",
            " ".join(f"{value:.17g}" for value in params[4:]),
        ]
        (cams_dir / f"cam_{output_id}.txt").write_text(
            "\n".join(camera_lines) + "\n", encoding="ascii", newline="\n"
        )
        camera_metadata.append({
            "index": output_id,
            "side": side,
            "colmap_camera_id": camera_id,
            "model": model,
            "width": width,
            "height": height,
            "params": list(params),
        })

    manifest = ["frame_id left_image right_image colmap_frame_id tcw_file"]
    for frame_index, pair in enumerate(pairs):
        manifest.append(
            f"{frame_index} {pair['left']} {pair['right']} {pair['colmap_frame_id']} "
            f"Tcws/tcw_{frame_index}.txt"
        )
    (output / "frames.txt").write_text(
        "\n".join(manifest) + "\n", encoding="utf-8", newline="\n"
    )

    max_left_error = max(pair["left_error"] for pair in pairs)
    max_right_error = max(pair["right_error"] for pair in pairs)
    baseline = sum(left_from_right[row][3] ** 2 for row in range(3)) ** 0.5
    metadata = {
        "frame_count": len(pairs),
        "pose_convention": "p_left = Tcw * p_world",
        "stereo_convention": "p_left = Tlr * p_right",
        "Tlr": left_from_right,
        "baseline": baseline,
        "cameras": camera_metadata,
        "max_left_pose_error": max_left_error,
        "max_right_pose_error": max_right_error,
    }
    (output / "stereo_calibration.json").write_text(
        json.dumps(metadata, indent=2) + "\n", encoding="ascii", newline="\n"
    )
    (output / "README.txt").write_text(
        "COLMAP stereo export\n"
        "\n"
        f"Frames: {len(pairs)}; frame 0 pairs {pairs[0]['left']} and {pairs[0]['right']}.\n"
        "Tcws/tcw_N.txt: left-camera world-to-camera pose Tcw.\n"
        "Tlr.txt: right-camera to left-camera transform; p_left = Tlr * p_right.\n"
        "cams/cam_0.txt: left intrinsics; cams/cam_1.txt: right intrinsics.\n"
        "Camera rows are: fx fy; cx cy; k1 k2 k3 k4 (COLMAP OPENCV_FISHEYE).\n"
        "Pose rows are: R row 0; R row 1; R row 2; tx; ty; tz.\n"
        "frames.txt records the exact left/right image pairing.\n",
        encoding="ascii",
        newline="\n",
    )

    print(f"exported {len(pairs)} stereo frames to {output}")
    print(f"left camera={left_camera_id}, right camera={right_camera_id}, baseline={baseline:.9g}")
    print(f"max pose reconstruction error: left={max_left_error:.3e}, right={max_right_error:.3e}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
