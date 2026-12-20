"""Compare exported tex keypoints with keypoints stored in a COLMAP database."""

from __future__ import annotations

import argparse
import csv
import sqlite3
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree


def read_tex_keypoints(path: Path) -> tuple[dict[int, np.ndarray], dict[int, tuple[int, int]]]:
    frames: dict[int, np.ndarray] = {}
    image_sizes: dict[int, tuple[int, int]] = {}
    tokens = path.read_text().split()
    index = 0
    while index < len(tokens):
        if tokens[index] != "fid":
            index += 1
            continue
        frame_id = int(tokens[index + 1])
        index += 2
        while index < len(tokens) and tokens[index] != "kpSize":
            if tokens[index] == "fid":
                raise ValueError(f"missing kpSize for frame {frame_id}")
            if tokens[index] == "imageSize":
                image_sizes[frame_id] = (int(tokens[index + 1]), int(tokens[index + 2]))
                index += 3
                continue
            index += 1
        if index >= len(tokens):
            raise ValueError(f"missing kpSize for frame {frame_id}")
        count = int(tokens[index + 1])
        index += 2
        values = np.asarray(tokens[index:index + 2 * count], dtype=np.float32)
        if values.size != 2 * count:
            raise ValueError(f"truncated keypoints for frame {frame_id}")
        frames[frame_id] = values.reshape(-1, 2)
        index += 2 * count
    return frames, image_sizes


def read_colmap_keypoints(database: Path, names: list[str]) -> dict[str, np.ndarray]:
    uri = f"file:{database.as_posix()}?mode=ro"
    connection = sqlite3.connect(uri, uri=True)
    try:
        placeholders = ",".join("?" for _ in names)
        rows = connection.execute(
            f"SELECT images.name, keypoints.rows, keypoints.cols, keypoints.data "
            f"FROM images JOIN keypoints USING(image_id) "
            f"WHERE images.name IN ({placeholders})",
            names,
        )
        result: dict[str, np.ndarray] = {}
        for name, row_count, column_count, blob in rows:
            values = np.frombuffer(blob, dtype=np.float32)
            expected = int(row_count) * int(column_count)
            if values.size != expected or column_count < 2:
                raise ValueError(f"invalid COLMAP keypoints for {name}")
            result[name] = values.reshape(row_count, column_count)[:, :2].copy()
        return result
    finally:
        connection.close()


def coverage(points: np.ndarray, width: int, height: int, grid: int = 12) -> float:
    if len(points) == 0:
        return 0.0
    x = np.clip((points[:, 0] * grid / width).astype(int), 0, grid - 1)
    y = np.clip((points[:, 1] * grid / height).astype(int), 0, grid - 1)
    return len(set(zip(x.tolist(), y.tolist()))) / float(grid * grid)


def radial_fractions(points: np.ndarray, width: int, height: int) -> tuple[float, float, float]:
    if len(points) == 0:
        return 0.0, 0.0, 0.0
    center = np.array([width / 2.0, height / 2.0])
    radius = np.linalg.norm((points - center) / (min(width, height) / 2.0), axis=1)
    return tuple(float(np.mean(radius >= threshold)) for threshold in (0.5, 0.75, 0.9))


def nearest_fractions(source: np.ndarray, target: np.ndarray) -> tuple[float, float, float, float]:
    if len(source) == 0 or len(target) == 0:
        return 0.0, 0.0, 0.0, 0.0
    distances = cKDTree(target).query(source, workers=-1)[0]
    return tuple(float(np.mean(distances <= threshold)) for threshold in (1.0, 2.0, 4.0, 8.0))


def draw_overlay(image_path: Path, tex: np.ndarray, colmap: np.ndarray, output: Path) -> None:
    image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
    if image is None:
        raise FileNotFoundError(image_path)
    image = cv2.resize(image, (image.shape[1] // 2, image.shape[0] // 2), interpolation=cv2.INTER_AREA)
    overlay = image.copy()
    rng = np.random.default_rng(0)
    for points, color in ((colmap / 2.0, (255, 220, 20)), (tex / 2.0, (30, 40, 255))):
        if len(points) > 4000:
            points = points[rng.choice(len(points), 4000, replace=False)]
        for x, y in points:
            cv2.circle(overlay, (int(round(x)), int(round(y))), 1, color, -1, cv2.LINE_AA)
    cv2.putText(overlay, "current", (25, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                (30, 40, 255), 2, cv2.LINE_AA)
    cv2.putText(overlay, "COLMAP", (180, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                (255, 220, 20), 2, cv2.LINE_AA)
    cv2.imwrite(str(output), overlay)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--tex-output", type=Path, required=True)
    parser.add_argument("--frames", type=int, default=200)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    args.output.mkdir(parents=True, exist_ok=True)
    tex_frames, tex_image_sizes = read_tex_keypoints(args.tex_output / "epipolar.txt")
    names = [f"cam{camera}/frame_{frame + 1:04d}.jpg"
             for frame in range(args.frames) for camera in range(2)]
    colmap_frames = read_colmap_keypoints(args.dataset / "database.db", names)
    missing = sorted(set(names) - set(colmap_frames))
    if missing:
        raise KeyError(f"missing {len(missing)} COLMAP images; first: {missing[0]}")

    width = height = 2880
    records = []
    for frame in range(args.frames):
        for camera in range(2):
            view_id = 2 * frame + camera
            name = f"cam{camera}/frame_{frame + 1:04d}.jpg"
            tex_width, tex_height = tex_image_sizes[view_id]
            tex_original = tex_frames[view_id] * np.array(
                [width / tex_width, height / tex_height], dtype=np.float32)
            colmap = colmap_frames[name]
            tex_radial = radial_fractions(tex_original, width, height)
            colmap_radial = radial_fractions(colmap, width, height)
            tex_near = nearest_fractions(tex_original, colmap)
            colmap_near = nearest_fractions(colmap, tex_original)
            records.append({
                "frame": frame,
                "camera": camera,
                "tex_count": len(tex_original),
                "colmap_count": len(colmap),
                "count_ratio": len(tex_original) / max(1, len(colmap)),
                "tex_grid_coverage": coverage(tex_original, width, height),
                "colmap_grid_coverage": coverage(colmap, width, height),
                "tex_outer_50": tex_radial[0],
                "tex_outer_75": tex_radial[1],
                "tex_outer_90": tex_radial[2],
                "colmap_outer_50": colmap_radial[0],
                "colmap_outer_75": colmap_radial[1],
                "colmap_outer_90": colmap_radial[2],
                "tex_near_colmap_1px": tex_near[0],
                "tex_near_colmap_2px": tex_near[1],
                "tex_near_colmap_4px": tex_near[2],
                "tex_near_colmap_8px": tex_near[3],
                "colmap_near_tex_1px": colmap_near[0],
                "colmap_near_tex_2px": colmap_near[1],
                "colmap_near_tex_4px": colmap_near[2],
                "colmap_near_tex_8px": colmap_near[3],
            })

    with (args.output / "per_image.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)

    lines = []
    numeric_fields = list(records[0])[2:]
    for camera in range(2):
        selected = [record for record in records if record["camera"] == camera]
        lines.append(f"camera {camera} images {len(selected)}")
        for field in numeric_fields:
            values = np.asarray([record[field] for record in selected], dtype=float)
            lines.append(
                f"{field} mean={values.mean():.6g} median={np.median(values):.6g} "
                f"p05={np.percentile(values, 5):.6g} p95={np.percentile(values, 95):.6g}")
    (args.output / "summary.txt").write_text("\n".join(lines) + "\n")

    for frame in sorted({0, min(99, args.frames - 1), args.frames - 1}):
        for camera in range(2):
            name = f"cam{camera}/frame_{frame + 1:04d}.jpg"
            draw_overlay(
                args.dataset / "images" / name,
                tex_frames[2 * frame + camera] * np.array(
                    [width / tex_image_sizes[2 * frame + camera][0],
                     height / tex_image_sizes[2 * frame + camera][1]], dtype=np.float32),
                colmap_frames[name],
                args.output / f"overlay_cam{camera}_frame_{frame + 1:04d}.jpg",
            )

    print(f"compared {len(records)} images; output={args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
