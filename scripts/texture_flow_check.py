#!/usr/bin/env python3
import argparse
import math
from collections import Counter, defaultdict
from pathlib import Path


def read_tokens(path):
    return Path(path).read_text(encoding="utf-8", errors="ignore").split()


def expect(tokens, index, value):
    if index >= len(tokens) or tokens[index] != value:
        got = tokens[index] if index < len(tokens) else "<eof>"
        raise ValueError(f"expected {value!r} at token {index}, got {got!r}")
    return index + 1


def read_epipolar(path):
    tokens = read_tokens(path)
    i = expect(tokens, 0, "FrameSize")
    frame_count = int(tokens[i])
    i += 1
    i = expect(tokens, i, "camera")
    camera = tuple(float(tokens[i + k]) for k in range(4))
    i += 4

    keypoints = [[] for _ in range(frame_count)]
    for _ in range(frame_count):
        i = expect(tokens, i, "fid")
        fid = int(tokens[i])
        i += 1
        i = expect(tokens, i, "kpSize")
        kp_size = int(tokens[i])
        i += 1
        pts = []
        for _ in range(kp_size):
            pts.append((float(tokens[i]), float(tokens[i + 1])))
            i += 2
        keypoints[fid] = pts

    i = expect(tokens, i, "MatchPairSize")
    pair_count = int(tokens[i])
    i += 1
    pairs = []
    for _ in range(pair_count):
        i = expect(tokens, i, "id1")
        id1 = int(tokens[i])
        i += 1
        i = expect(tokens, i, "id2")
        id2 = int(tokens[i])
        i += 1
        i = expect(tokens, i, "matchSize")
        match_size = int(tokens[i])
        i += 1
        matches = []
        for _ in range(match_size):
            matches.append((int(tokens[i]), int(tokens[i + 1])))
            i += 2
        pairs.append((id1, id2, matches))
    return camera, keypoints, pairs


def read_poses(path):
    tokens = read_tokens(path)
    i = expect(tokens, 0, "FrameSize")
    frame_count = int(tokens[i])
    i += 1
    poses = [None] * frame_count
    for _ in range(frame_count):
        i = expect(tokens, i, "id")
        fid = int(tokens[i])
        i += 1
        i = expect(tokens, i, "R")
        values = [float(tokens[i + k]) for k in range(9)]
        R = [values[0:3], values[3:6], values[6:9]]
        i += 9
        i = expect(tokens, i, "t")
        t = [float(tokens[i + k]) for k in range(3)]
        i += 3
        poses[fid] = (R, t)
    return poses


def pixel_ray(uv, camera):
    fx, fy, cx, cy = camera
    ray = [(uv[0] - cx) / fx, (uv[1] - cy) / fy, 1.0]
    n = math.sqrt(sum(x * x for x in ray))
    return [x / n for x in ray] if n > 0 else ray


def mat_vec_mul(R, p):
    return [
        R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2],
        R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2],
        R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2],
    ]


def vec_add(a, b):
    return [a[i] + b[i] for i in range(len(a))]


def all_finite(values):
    return all(math.isfinite(x) for x in values)


def project(point, pose, camera):
    R, t = pose
    pc = vec_add(mat_vec_mul(R, point), t)
    if not all_finite(pc) or abs(pc[2]) < 1e-12:
        return None, pc
    fx, fy, cx, cy = camera
    uv = [fx * pc[0] / pc[2] + cx, fy * pc[1] / pc[2] + cy]
    return uv, pc


def jacobi_eigen_smallest(A):
    n = 4
    D = [[float(A[r][c]) for c in range(n)] for r in range(n)]
    V = [[1.0 if r == c else 0.0 for c in range(n)] for r in range(n)]

    for _ in range(80):
        p, q = 0, 1
        max_off = abs(D[p][q])
        for r in range(n):
            for c in range(r + 1, n):
                value = abs(D[r][c])
                if value > max_off:
                    max_off = value
                    p, q = r, c
        if max_off < 1e-12:
            break

        app = D[p][p]
        aqq = D[q][q]
        apq = D[p][q]
        tau = (aqq - app) / (2.0 * apq)
        sign = 1.0 if tau >= 0.0 else -1.0
        t = sign / (abs(tau) + math.sqrt(1.0 + tau * tau))
        c = 1.0 / math.sqrt(1.0 + t * t)
        s = t * c

        for k in range(n):
            if k == p or k == q:
                continue
            dkp = D[k][p]
            dkq = D[k][q]
            D[k][p] = D[p][k] = c * dkp - s * dkq
            D[k][q] = D[q][k] = s * dkp + c * dkq
        D[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq
        D[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq
        D[p][q] = D[q][p] = 0.0

        for k in range(n):
            vkp = V[k][p]
            vkq = V[k][q]
            V[k][p] = c * vkp - s * vkq
            V[k][q] = s * vkp + c * vkq

    smallest = min(range(n), key=lambda idx: D[idx][idx])
    return [V[r][smallest] for r in range(n)]


def triangulate_dlt(observations, keypoints, poses, camera):
    A = [[0.0 for _ in range(4)] for _ in range(4)]
    for frame_id, kp_id in observations:
        ray = pixel_ray(keypoints[frame_id][kp_id], camera)
        R, t = poses[frame_id]
        T = [
            [R[0][0], R[0][1], R[0][2], t[0]],
            [R[1][0], R[1][1], R[1][2], t[1]],
            [R[2][0], R[2][1], R[2][2], t[2]],
        ]
        term = [[0.0 for _ in range(4)] for _ in range(3)]
        for r in range(3):
            for c in range(4):
                projected = sum(ray[r] * ray[k] * T[k][c] for k in range(3))
                term[r][c] = T[r][c] - projected
        for r in range(4):
            for c in range(4):
                A[r][c] += sum(term[k][r] * term[k][c] for k in range(3))
    h = jacobi_eigen_smallest(A)
    if not all_finite(h) or abs(h[3]) < 1e-12:
        return None
    return [h[0] / h[3], h[1] / h[3], h[2] / h[3]]


def reprojection_stats(point, observations, keypoints, poses, camera):
    depths = []
    errs = []
    for frame_id, kp_id in observations:
        uv, pc = project(point, poses[frame_id], camera)
        if uv is None:
            depths.append(float("nan"))
            errs.append(float("inf"))
            continue
        depths.append(float(pc[2]))
        obs = keypoints[frame_id][kp_id]
        errs.append(float(math.hypot(obs[0] - uv[0], obs[1] - uv[1])))
    finite_errs = [e for e in errs if math.isfinite(e)]
    finite_errs_sorted = sorted(finite_errs)
    if finite_errs_sorted:
        mid = len(finite_errs_sorted) // 2
        if len(finite_errs_sorted) % 2:
            median = finite_errs_sorted[mid]
        else:
            median = 0.5 * (finite_errs_sorted[mid - 1] + finite_errs_sorted[mid])
    else:
        median = float("inf")
    return {
        "positive_depths": sum(d > 1e-6 for d in depths if math.isfinite(d)),
        "negative_depths": sum(d < -1e-6 for d in depths if math.isfinite(d)),
        "max_error": max(finite_errs) if finite_errs else float("inf"),
        "median_error": median,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--epipolar", default="tmp/epipolar.txt")
    parser.add_argument("--poses", default="tmp/globalPoses2.txt")
    parser.add_argument("--min-other-observations", type=int, default=3)
    parser.add_argument("--max-candidates", type=int, default=20000)
    parser.add_argument("--report", default="tmp/texture_flow_check_report.txt")
    args = parser.parse_args()

    camera, keypoints, pairs = read_epipolar(args.epipolar)
    poses = read_poses(args.poses)

    direct = [defaultdict(list) for _ in keypoints]
    total_matches = 0
    pair_gaps = Counter()
    match_sizes = []
    for id1, id2, matches in pairs:
        pair_gaps[id2 - id1] += 1
        match_sizes.append(len(matches))
        for kp1, kp2 in matches:
            if 0 <= kp1 < len(keypoints[id1]) and 0 <= kp2 < len(keypoints[id2]):
                direct[id1][kp1].append((id2, kp2))
                direct[id2][kp2].append((id1, kp1))
                total_matches += 1

    neighbor_hist = Counter()
    candidates = []
    for frame_id, frame_neighbors in enumerate(direct):
        for kp_id, neighbors in frame_neighbors.items():
            neighbor_hist[len(neighbors)] += 1
            if len(neighbors) >= args.min_other_observations:
                candidates.append([(frame_id, kp_id)] + neighbors)

    tri_attempts = candidates[: args.max_candidates]
    tri_success = 0
    all_positive = 0
    all_negative = 0
    mixed_depth = 0
    low_reproj = 0
    sample_lines = []
    for obs in tri_attempts:
        p = triangulate_dlt(obs, keypoints, poses, camera)
        if p is None:
            continue
        tri_success += 1
        stats = reprojection_stats(p, obs, keypoints, poses, camera)
        if stats["positive_depths"] == len(obs):
            all_positive += 1
        elif stats["negative_depths"] == len(obs):
            all_negative += 1
        else:
            mixed_depth += 1
        if stats["positive_depths"] == len(obs) and stats["max_error"] <= 10.0:
            low_reproj += 1
        if len(sample_lines) < 8:
            sample_lines.append(
                f"obs={len(obs)} pos_depth={stats['positive_depths']} neg_depth={stats['negative_depths']} "
                f"median_err={stats['median_error']:.3f} max_err={stats['max_error']:.3f} point={p}"
            )

    report = []
    report.append(f"epipolar={args.epipolar}")
    report.append(f"poses={args.poses}")
    report.append(f"frames={len(keypoints)} pairs={len(pairs)} total_valid_matches={total_matches}")
    report.append(f"camera fx fy cx cy={camera}")
    report.append(f"pair_gap_hist={dict(sorted(pair_gaps.items()))}")
    if match_sizes:
        sorted_match_sizes = sorted(match_sizes)
        mid = len(sorted_match_sizes) // 2
        median_match_size = (
            sorted_match_sizes[mid]
            if len(sorted_match_sizes) % 2
            else 0.5 * (sorted_match_sizes[mid - 1] + sorted_match_sizes[mid])
        )
        report.append(
            "match_size min/median/max="
            f"{min(match_sizes)}/{median_match_size:.1f}/{max(match_sizes)}"
        )
    report.append(f"direct_neighbor_hist={dict(sorted(neighbor_hist.items()))}")
    report.append(
        f"original_landmark_candidates(min_other={args.min_other_observations})={len(candidates)}"
    )
    report.append(
        f"dlt_checked={len(tri_attempts)} dlt_success={tri_success} "
        f"all_positive={all_positive} all_negative={all_negative} mixed_depth={mixed_depth} "
        f"all_positive_max_reproj<=10px={low_reproj}"
    )
    report.append("samples:")
    report.extend(sample_lines)

    out = Path(args.report)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text("\n".join(report) + "\n", encoding="utf-8")
    print("\n".join(report))


if __name__ == "__main__":
    main()
