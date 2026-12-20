#!/usr/bin/env python3
"""Extract camera intrinsics and image poses from a COLMAP sparse model."""

from __future__ import annotations

import argparse
import json
import struct
from pathlib import Path
from typing import Any


CAMERA_MODELS = {
    0: ("SIMPLE_PINHOLE", 3),
    1: ("PINHOLE", 4),
    2: ("SIMPLE_RADIAL", 4),
    3: ("RADIAL", 5),
    4: ("OPENCV", 8),
    5: ("OPENCV_FISHEYE", 8),
    6: ("FULL_OPENCV", 12),
    7: ("FOV", 5),
    8: ("SIMPLE_RADIAL_FISHEYE", 4),
    9: ("RADIAL_FISHEYE", 5),
    10: ("THIN_PRISM_FISHEYE", 12),
    11: ("RAD_TAN_THIN_PRISM_FISHEYE", 14),
}


def read_exact(handle, size: int) -> bytes:
    data = handle.read(size)
    if len(data) != size:
        raise ValueError("truncated COLMAP binary file")
    return data


def read_cameras(path: Path) -> dict[int, tuple[str, int, int, tuple[float, ...]]]:
    cameras: dict[int, tuple[str, int, int, tuple[float, ...]]] = {}
    with path.open("rb") as handle:
        count = struct.unpack("<Q", read_exact(handle, 8))[0]
        for _ in range(count):
            camera_id, model_id = struct.unpack("<ii", read_exact(handle, 8))
            width, height = struct.unpack("<QQ", read_exact(handle, 16))
            try:
                model, parameter_count = CAMERA_MODELS[model_id]
            except KeyError as error:
                raise ValueError(f"unsupported COLMAP camera model id {model_id}") from error
            params = struct.unpack(
                f"<{parameter_count}d", read_exact(handle, 8 * parameter_count)
            )
            cameras[camera_id] = (model, width, height, params)
    return cameras


def read_images_detailed(path: Path) -> list[dict[str, Any]]:
    records = []
    with path.open("rb") as handle:
        count = struct.unpack("<Q", read_exact(handle, 8))[0]
        for _ in range(count):
            image_id = struct.unpack("<I", read_exact(handle, 4))[0]
            qvec = struct.unpack("<4d", read_exact(handle, 32))
            tvec = struct.unpack("<3d", read_exact(handle, 24))
            camera_id = struct.unpack("<i", read_exact(handle, 4))[0]
            name_bytes = bytearray()
            while True:
                byte = read_exact(handle, 1)
                if byte == b"\x00":
                    break
                name_bytes.extend(byte)
            name = name_bytes.decode("utf-8")
            point_count = struct.unpack("<Q", read_exact(handle, 8))[0]
            handle.seek(24 * point_count, 1)
            records.append({
                "image_id": image_id,
                "name": name,
                "camera_id": camera_id,
                "qvec": qvec,
                "tvec": tvec,
            })
    return records


def read_images(path: Path) -> list[tuple[str, int, tuple[float, ...], tuple[float, ...]]]:
    """Compatibility wrapper returning the original four-field records."""
    return [
        (record["name"], record["camera_id"], record["qvec"], record["tvec"])
        for record in read_images_detailed(path)
    ]


def read_rigs(path: Path) -> list[dict[str, Any]]:
    """Read COLMAP rigs.bin, including fixed sensor-from-rig transforms."""
    rigs: list[dict[str, Any]] = []
    with path.open("rb") as handle:
        count = struct.unpack("<Q", read_exact(handle, 8))[0]
        for _ in range(count):
            rig_id = struct.unpack("<I", read_exact(handle, 4))[0]
            sensor_count = struct.unpack("<I", read_exact(handle, 4))[0]
            sensors: list[dict[str, Any]] = []
            reference: dict[str, Any] | None = None
            if sensor_count:
                sensor_type, sensor_id = struct.unpack("<iI", read_exact(handle, 8))
                reference = {"type": sensor_type, "id": sensor_id}
                sensors.append({
                    "type": sensor_type, "id": sensor_id,
                    "has_pose": True,
                    "qvec": (1.0, 0.0, 0.0, 0.0),
                    "tvec": (0.0, 0.0, 0.0),
                })
            for _ in range(max(0, sensor_count - 1)):
                sensor_type, sensor_id = struct.unpack("<iI", read_exact(handle, 8))
                has_pose = struct.unpack("<B", read_exact(handle, 1))[0] != 0
                qvec = (1.0, 0.0, 0.0, 0.0)
                tvec = (0.0, 0.0, 0.0)
                if has_pose:
                    qvec = struct.unpack("<4d", read_exact(handle, 32))
                    tvec = struct.unpack("<3d", read_exact(handle, 24))
                sensors.append({
                    "type": sensor_type, "id": sensor_id,
                    "has_pose": has_pose, "qvec": qvec, "tvec": tvec,
                })
            rigs.append({"rig_id": rig_id, "reference": reference, "sensors": sensors})
    return rigs


def read_frames(path: Path) -> list[dict[str, Any]]:
    """Read COLMAP frames.bin and its rig-frame/image associations."""
    frames: list[dict[str, Any]] = []
    with path.open("rb") as handle:
        count = struct.unpack("<Q", read_exact(handle, 8))[0]
        for _ in range(count):
            frame_id, rig_id = struct.unpack("<II", read_exact(handle, 8))
            qvec = struct.unpack("<4d", read_exact(handle, 32))
            tvec = struct.unpack("<3d", read_exact(handle, 24))
            data_count = struct.unpack("<I", read_exact(handle, 4))[0]
            data = []
            for _ in range(data_count):
                sensor_type, sensor_id = struct.unpack("<iI", read_exact(handle, 8))
                data_id = struct.unpack("<Q", read_exact(handle, 8))[0]
                data.append({"sensor_type": sensor_type, "sensor_id": sensor_id,
                             "data_id": data_id})
            frames.append({"frame_id": frame_id, "rig_id": rig_id,
                           "qvec": qvec, "tvec": tvec, "data": data})
    return frames


def rigid_matrix(qvec: tuple[float, ...], tvec: tuple[float, ...]) -> list[list[float]]:
    rotation = qvec_to_rotation(qvec)
    return [list(row) + [float(t)] for row, t in zip(rotation, tvec)] + [[0.0, 0.0, 0.0, 1.0]]


def rigid_multiply(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def rigid_inverse(a: list[list[float]]) -> list[list[float]]:
    result = [[0.0] * 4 for _ in range(4)]
    for i in range(3):
        for j in range(3):
            result[i][j] = a[j][i]
        result[i][3] = -sum(result[i][k] * a[k][3] for k in range(3))
    result[3][3] = 1.0
    return result


def write_matrix(path: Path, matrix: list[list[float]]) -> None:
    path.write_text(
        "\n".join(" ".join(f"{value:.17g}" for value in row[:4]) for row in matrix[:3]) + "\n",
        encoding="ascii", newline="\n",
    )


def qvec_to_rotation(qvec: tuple[float, ...]) -> tuple[tuple[float, ...], ...]:
    qw, qx, qy, qz = qvec
    return (
        (1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)),
        (2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)),
        (2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)),
    )


def write_pose(path: Path, qvec: tuple[float, ...], tvec: tuple[float, ...]) -> None:
    rotation = qvec_to_rotation(qvec)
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
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    root = args.input.resolve()
    sparse = root / "sparse" / "0"
    cameras = read_cameras(sparse / "cameras.bin")
    images = read_images_detailed(sparse / "images.bin")
    rigs_path = sparse / "rigs.bin"
    frames_path = sparse / "frames.bin"
    rigs = read_rigs(rigs_path) if rigs_path.is_file() else []
    frames = read_frames(frames_path) if frames_path.is_file() else []
    args.output.mkdir(parents=True, exist_ok=True)

    grouped: dict[str, list[dict[str, Any]]] = {}
    for record in images:
        prefix = record["name"].replace("\\", "/").split("/", 1)[0]
        grouped.setdefault(prefix, []).append(record)

    manifest = [
        "camera frame_id image_name image_id camera_id model colmap_frame_id "
        "rig_id width height camera_file pose_file"
    ]
    for prefix, records in sorted(grouped.items()):
        records.sort(key=lambda record: record["name"])
        camera_ids = {record["camera_id"] for record in records}
        if len(camera_ids) != 1:
            raise ValueError(f"{prefix} contains multiple camera ids: {camera_ids}")
        camera_id = next(iter(camera_ids))
        model, width, height, params = cameras[camera_id]
        camera_dir = args.output / prefix
        camera_dir.mkdir(parents=True, exist_ok=True)
        (camera_dir / "cam_0.txt").write_text(
            f"model = {model.lower()}\n"
            f"params = {' '.join(f'{value:.17g}' for value in params)}\n"
            f"source = COLMAP sparse/0 camera_id={camera_id}\n",
            encoding="ascii",
            newline="\n",
        )
        for frame_id, record in enumerate(records):
            write_pose(camera_dir / f"rt_{frame_id}.txt", record["qvec"], record["tvec"])
            manifest.append(
                f"{prefix} {frame_id} {record['name']} {record['image_id']} {camera_id} {model} "
                f"-1 -1 {width} {height} {prefix}/cam_0.txt {prefix}/rt_{frame_id}.txt"
            )

    # COLMAP's rig and frame files contain the fixed stereo calibration and
    # the per-capture rig pose. Keep them as explicit text/JSON artifacts so
    # downstream code can use the left/right transform without recomputing it.
    if rigs:
        rig_json: list[dict[str, Any]] = []
        for rig in rigs:
            rig_entry = {"rig_id": rig["rig_id"], "reference": rig["reference"], "sensors": []}
            for sensor in rig["sensors"]:
                rig_entry["sensors"].append({
                    **sensor,
                    "sensor_from_rig": rigid_matrix(sensor["qvec"], sensor["tvec"]),
                })
            rig_json.append(rig_entry)
        (args.output / "rig_calibration.json").write_text(
            json.dumps(rig_json, indent=2), encoding="ascii", newline="\n"
        )

        for rig in rigs:
            for sensor in rig["sensors"]:
                write_matrix(
                    args.output / f"sensor_{sensor['id']}_from_rig.txt",
                    rigid_matrix(sensor["qvec"], sensor["tvec"]),
                )

            if len(rig["sensors"]) >= 2:
                left = rig["sensors"][0]
                right = rig["sensors"][1]
                left_from_rig = rigid_matrix(left["qvec"], left["tvec"])
                right_from_rig = rigid_matrix(right["qvec"], right["tvec"])
                right_from_left = rigid_multiply(right_from_rig, rigid_inverse(left_from_rig))
                left_from_right = rigid_multiply(left_from_rig, rigid_inverse(right_from_rig))
                stereo_lines = [
                    "StereoTransformVersion 1",
                    f"left_sensor {left['id']}",
                    f"right_sensor {right['id']}",
                    "right_from_left",
                    *[" ".join(f"{value:.17g}" for value in row[:4]) for row in right_from_left[:3]],
                    "left_from_right",
                    *[" ".join(f"{value:.17g}" for value in row[:4]) for row in left_from_right[:3]],
                    "convention T_right_left = T_right_rig * inverse(T_left_rig)",
                ]
                (args.output / "left_right_transform.txt").write_text(
                    "\n".join(stereo_lines) + "\n", encoding="ascii", newline="\n"
                )

    frame_lookup: dict[int, dict[str, Any]] = {}
    for frame in frames:
        frame_lookup[frame["frame_id"]] = frame
        write_pose(args.output / f"rig_rt_{frame['frame_id']}.txt", frame["qvec"], frame["tvec"])

    # Add the COLMAP frame/rig association to the manifest after the image
    # records have been indexed by image ID.
    image_to_frame: dict[int, tuple[int, int]] = {}
    for frame in frames:
        for data in frame["data"]:
            image_to_frame[int(data["data_id"])] = (frame["frame_id"], frame["rig_id"])
    if frames:
        updated_manifest = [manifest[0]]
        for line in manifest[1:]:
            fields = line.split()
            image_id = int(fields[3])
            colmap_frame_id, rig_id = image_to_frame.get(image_id, (-1, -1))
            fields[6] = str(colmap_frame_id)
            fields[7] = str(rig_id)
            updated_manifest.append(" ".join(fields))
        manifest = updated_manifest

    # The image poses in images.bin should equal the pose reconstructed from
    # the rig files. Record the largest discrepancy so a malformed export is
    # visible instead of silently producing inconsistent calibration.
    pose_error = None
    if frames and rigs:
        frame_by_id = {frame["frame_id"]: frame for frame in frames}
        sensor_by_id = {
            sensor["id"]: sensor
            for rig in rigs
            for sensor in rig["sensors"]
        }
        largest = 0.0
        for record in images:
            association = image_to_frame.get(int(record["image_id"]))
            if association is None:
                continue
            frame_id, _ = association
            frame = frame_by_id.get(frame_id)
            sensor = sensor_by_id.get(int(record["camera_id"]))
            if frame is None or sensor is None:
                continue
            expected = rigid_multiply(
                rigid_matrix(sensor["qvec"], sensor["tvec"]),
                rigid_matrix(frame["qvec"], frame["tvec"]),
            )
            actual = rigid_matrix(record["qvec"], record["tvec"])
            largest = max(
                largest,
                max(abs(actual[i][j] - expected[i][j]) for i in range(3) for j in range(4)),
            )
        pose_error = largest

    (args.output / "manifest.txt").write_text(
        "\n".join(manifest) + "\n", encoding="utf-8", newline="\n"
    )
    print(f"parsed {len(images)} COLMAP image poses into {args.output}")
    if rigs:
        print(f"parsed {len(rigs)} rig calibration(s); wrote left/right transform")
    else:
        print("COLMAP model has no rigs.bin; left/right rig transform was not available")
    if frames:
        print(f"parsed {len(frames)} rig frame poses from frames.bin")
    if pose_error is not None:
        print(f"image-vs-rig pose max abs error: {pose_error:.3e}")
    for prefix, records in sorted(grouped.items()):
        camera_id = records[0]["camera_id"]
        model, width, height, params = cameras[camera_id]
        print(
            f"{prefix}: frames={len(records)} camera_id={camera_id} "
            f"model={model} size={width}x{height} params={len(params)}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
