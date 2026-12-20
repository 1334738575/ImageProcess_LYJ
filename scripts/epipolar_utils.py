"""Shared epipolar geometry utilities for feature-match scripts.

Produces files identical to C++ TexDataIo::readEpipolarFile / dumpTexToDirectory format.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Sequence

import numpy as np


def normalize_keypoints(
    pts: np.ndarray, K: np.ndarray
) -> np.ndarray:
    """Convert pixel coordinates to normalized image coordinates."""
    inv_K = np.linalg.inv(K)
    pts_h = np.hstack([pts, np.ones((len(pts), 1))])
    norm = pts_h @ inv_K.T
    return norm[:, :2]


def relative_pose_from_matches(
    points0: np.ndarray,
    points1: np.ndarray,
    K0: np.ndarray,
    K1: np.ndarray,
    ransac_threshold: float = 1.0,
    ransac_prob: float = 0.999,
    min_inlier_ratio: float = 0.25,
) -> dict[str, Any] | None:
    """Estimate essential matrix from matched keypoints using 5-point RANSAC.

    Returns None when the estimated model is not valid.
    """
    import cv2

    if len(points0) < 8:
        return None

    norm0 = normalize_keypoints(points0, K0)
    norm1 = normalize_keypoints(points1, K1)

    E, mask = cv2.findEssentialMat(
        norm0,
        norm1,
        K0,
        method=cv2.RANSAC,
        prob=ransac_prob,
        threshold=ransac_threshold,
    )
    if E is None or E.shape != (3, 3):
        return None

    inlier_mask = mask.ravel().astype(bool)
    inlier_count = int(inlier_mask.sum())
    if inlier_count < 8 or inlier_count < int(len(points0) * min_inlier_ratio):
        return None

    num_rt, R, t, _ = cv2.recoverPose(E, norm0[inlier_mask], norm1[inlier_mask], K0)
    if num_rt == 0:
        return None

    inlier_indices = np.nonzero(inlier_mask)[0]
    return {
        "type": "essential",
        "R": R.astype(np.float64),
        "t": t.ravel().astype(np.float64),
        "E": E,
        "inlier_mask": inlier_mask,
        "inlier_indices": inlier_indices,
        "inlier_count": inlier_count,
        "total_count": len(points0),
        "inlier_ratio": inlier_count / len(points0),
    }


def _build_K(fx: float, fy: float, cx: float, cy: float) -> np.ndarray:
    K = np.eye(3, dtype=np.float64)
    K[0, 0] = fx
    K[1, 1] = fy
    K[0, 2] = cx
    K[1, 2] = cy
    return K


def filter_and_verify_matches(
    keypoints_list: list[Sequence[tuple[float, float]]],
    pair_matches: list[tuple[int, int, list[tuple[int, int]]]],
    camera: tuple[float, float, float, float],
    image_sizes: list[tuple[int, int]],
    ransac_threshold: float = 1.0,
    verbose: bool = False,
) -> tuple[list[dict[str, Any]], list[tuple[int, int, np.ndarray, np.ndarray]]]:
    """Filter match pairs through RANSAC essential matrix verification.

    Returns (verified_pairs_info, filtered_match_pairs).
    """
    fx, fy, cx, cy = camera
    K = _build_K(fx, fy, cx, cy)

    verified: list[dict[str, Any]] = []
    filtered: list[tuple[int, int, np.ndarray, np.ndarray]] = []

    for id1, id2, matches in pair_matches:
        if len(matches) < 8:
            if verbose:
                print(f"  [{id1},{id2}] skip: only {len(matches)} matches")
            continue

        pts0 = np.array([keypoints_list[id1][m[0]] for m in matches], dtype=np.float64)
        pts1 = np.array([keypoints_list[id2][m[1]] for m in matches], dtype=np.float64)

        result = relative_pose_from_matches(pts0, pts1, K, K, ransac_threshold=ransac_threshold)
        if result is None:
            if verbose:
                print(f"  [{id1},{id2}] skip: RANSAC failed")
            continue

        # Build filtered inlier matches
        inlier_indices = result["inlier_indices"]
        inlier_matches = np.column_stack([
            np.array([matches[i][0] for i in inlier_indices], dtype=np.int32),
            np.array([matches[i][1] for i in inlier_indices], dtype=np.int32),
        ])

        verified.append(result)
        filtered.append((id1, id2, inlier_indices, inlier_matches))

        if verbose:
            print(
                f"  [{id1},{id2}] {result['inlier_count']}/{result['total_count']} "
                f"inliers ({result['inlier_ratio']:.1%})"
            )

    return verified, filtered


def write_epipolar_text(
    path: Path,
    keypoints_list: list[Sequence[tuple[float, float]]],
    image_sizes: list[tuple[int, int]],
    camera_model: str,
    camera_params: Sequence[float],
    filtered_matches: list[tuple[int, int, np.ndarray, np.ndarray]],
    model_info: list[dict[str, Any]],
) -> None:
    """Write combined epipolar.txt in TexDataIo::readEpipolarFile format."""
    frame_count = len(keypoints_list)
    pair_count = len(filtered_matches)

    lines = [
        f"FrameSize {frame_count}",
        f"camera {camera_model} {len(camera_params)} "
        + " ".join(f"{value:.17g}" for value in camera_params),
    ]

    for fid in range(frame_count):
        w, h = image_sizes[fid]
        kps = keypoints_list[fid]
        lines.append(f"fid {fid}")
        lines.append(f"imageSize {w} {h}")
        lines.append(f"kpSize {len(kps)}")
        lines.append(" ".join(f"{x:.9g} {y:.9g}" for x, y in kps))

    lines.append(f"MatchPairSize {pair_count}")
    for idx, ((id1, id2, _, inlier_matches), info) in enumerate(
        zip(filtered_matches, model_info)
    ):
        model_name = "essential" if info["type"] == "essential" else "homography"
        lines.append(f"id1 {id1} id2 {id2}")
        lines.append(f"model {model_name}")
        lines.append(f"matchSize {len(inlier_matches)}")
        lines.append(
            " ".join(f"{int(m[0])} {int(m[1])}" for m in inlier_matches)
        )

    _atomic_write(path, "\n".join(lines) + "\n")


def write_rel_pose_text(
    path: Path,
    frame_count: int,
    filtered_matches: list[tuple[int, int, np.ndarray, np.ndarray]],
    model_info: list[dict[str, Any]],
) -> None:
    """Write relPose.txt with per-pair relative poses."""
    lines = [f"FrameSize {frame_count}", f"PairSize {len(filtered_matches)}"]

    for (id1, id2, _, inlier_matches), info in zip(filtered_matches, model_info):
        model_name = "essential" if info["type"] == "essential" else "homography"
        R = info["R"]
        t = info["t"]

        lines.append(f"id1 {id1} id2 {id2}")
        lines.append(f"model {model_name}")
        lines.append(f"plane 0 0 0 0")
        lines.append(
            f"quality {info['inlier_count']} 0 0"
        )
        lines.append("R")
        lines.append(
            f"{R[0, 0]:.17g} {R[0, 1]:.17g} {R[0, 2]:.17g} "
            f"{R[1, 0]:.17g} {R[1, 1]:.17g} {R[1, 2]:.17g} "
            f"{R[2, 0]:.17g} {R[2, 1]:.17g} {R[2, 2]:.17g}"
        )
        lines.append("t")
        lines.append(f"{t[0]:.17g} {t[1]:.17g} {t[2]:.17g}")

    _atomic_write(path, "\n".join(lines) + "\n")


def write_global_poses(
    path: Path,
    poses: list[Any],
) -> None:
    """Write globalPose.txt in TexDataIo::readGlobalPoses format."""
    lines = [f"FrameSize {len(poses)}"]
    for fid, pose in enumerate(poses):
        R = pose.getR() if hasattr(pose, "getR") else pose[:3, :3]
        t = pose.gett() if hasattr(pose, "gett") else pose[:3, 3]
        lines.append(f"id {fid}")
        lines.append("R")
        lines.append(
            f"{R[0, 0]:.17g} {R[0, 1]:.17g} {R[0, 2]:.17g} "
            f"{R[1, 0]:.17g} {R[1, 1]:.17g} {R[1, 2]:.17g} "
            f"{R[2, 0]:.17g} {R[2, 1]:.17g} {R[2, 2]:.17g}"
        )
        lines.append("t")
        lines.append(f"{t[0]:.17g} {t[1]:.17g} {t[2]:.17g}")
    _atomic_write(path, "\n".join(lines) + "\n")


def _atomic_write(path: Path, contents: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    with tmp.open("w", encoding="utf-8", newline="\n") as f:
        f.write(contents)
    tmp.replace(path)
