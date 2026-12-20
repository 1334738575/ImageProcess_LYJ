from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from typing import Any

from epipolar_utils import (
    filter_and_verify_matches,
    write_epipolar_text,
    write_rel_pose_text,
)


def parse_args() -> argparse.Namespace:
    repo_root = Path(__file__).resolve().parents[1] / "thirdParty"
    parser = argparse.ArgumentParser(
        description="Extract and match image pairs with RoMaV2."
    )
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, default=Path("tmp"))
    parser.add_argument("--pairs", type=Path)
    parser.add_argument("--camera", type=Path)
    parser.add_argument("--romav2-root", type=Path, default=repo_root / "ROMA")
    parser.add_argument("--weights", type=Path)
    parser.add_argument(
        "--setting",
        choices=("turbo", "fast", "base", "precise"),
        default="precise",
    )
    parser.add_argument("--num-matches", type=int, default=5000)
    parser.add_argument("--image-extension", default=".jpg")
    parser.add_argument("--filter", action="store_true",
                        help="Run RANSAC essential-matrix verification and filter outliers")
    parser.add_argument("--ransac-threshold", type=float, default=1.0,
                        help="RANSAC inlier threshold in pixels (default: 1.0)")
    parser.add_argument("--epipolar", action="store_true",
                        help="Also write combined epipolar.txt + relPose.txt")
    return parser.parse_args()


def expect(tokens: list[str], index: int, expected: str) -> int:
    if index >= len(tokens) or tokens[index] != expected:
        actual = "EOF" if index >= len(tokens) else repr(tokens[index])
        raise ValueError(f"expected {expected!r}, got {actual}")
    return index + 1


def read_pairs(path: Path) -> tuple[int, list[tuple[int, int]]]:
    tokens = path.read_text(encoding="utf-8").split()
    index = expect(tokens, 0, "PairTextVersion")
    if index >= len(tokens) or int(tokens[index]) != 1:
        raise ValueError("only PairTextVersion 1 is supported")
    index += 1
    index = expect(tokens, index, "FrameSize")
    frame_count = int(tokens[index])
    index += 1
    index = expect(tokens, index, "PairSize")
    pair_count = int(tokens[index])
    index += 1
    if frame_count <= 0 or pair_count < 0:
        raise ValueError("invalid frame or pair count")

    pairs: list[tuple[int, int]] = []
    seen: set[tuple[int, int]] = set()
    for _ in range(pair_count):
        index = expect(tokens, index, "id1")
        id1 = int(tokens[index])
        index += 1
        index = expect(tokens, index, "id2")
        id2 = int(tokens[index])
        index += 1
        if id1 < 0 or id2 < 0 or id1 >= frame_count or id2 >= frame_count or id1 == id2:
            raise ValueError(f"invalid frame pair ({id1}, {id2})")
        pair = (min(id1, id2), max(id1, id2))
        if pair in seen:
            raise ValueError(f"duplicate frame pair {pair}")
        seen.add(pair)
        pairs.append(pair)
    if index != len(tokens):
        raise ValueError("unexpected trailing data in pairs file")
    return frame_count, pairs


def read_camera(path: Path) -> tuple[float, float, float, float]:
    values: list[float] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        fields = line.split()
        if not fields:
            continue
        try:
            values.append(float(fields[-1]))
        except ValueError:
            continue
        if len(values) == 4:
            break
    if len(values) != 4:
        raise ValueError(f"expected four camera parameters in {path}")
    return values[0], values[1], values[2], values[3]


def atomic_write(path: Path, contents: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    with temporary.open("w", encoding="utf-8", newline="\n") as file:
        file.write(contents)
    temporary.replace(path)


def write_features(
    path: Path,
    features: list[list[tuple[float, float]]],
    image_sizes: list[tuple[int, int]],
    camera: tuple[float, float, float, float],
) -> None:
    fx, fy, cx, cy = camera
    lines = ["FeatureTextVersion 2", f"FrameSize {len(features)}"]
    for frame_id, keypoints in enumerate(features):
        width, height = image_sizes[frame_id]
        lines.append(f"fid {frame_id}")
        lines.append(f"camera {width} {height} {fx:.17g} {fy:.17g} {cx:.17g} {cy:.17g}")
        lines.append(f"kpSize {len(keypoints)}")
        lines.extend(f"{x:.9g} {y:.9g}" for x, y in keypoints)
    atomic_write(path, "\n".join(lines) + "\n")


def write_matches(
    path: Path, pair_matches: list[tuple[int, int, list[tuple[int, int]]]]
) -> None:
    lines = ["RawMatchTextVersion 2", f"PairSize {len(pair_matches)}"]
    for id1, id2, matches in pair_matches:
        lines.append(f"id1 {id1} id2 {id2}")
        lines.append(f"matchSize {len(matches)}")
        lines.extend(f"{index1} {index2}" for index1, index2 in matches)
    atomic_write(path, "\n".join(lines) + "\n")


def load_local_weights(torch_module: Any, path: Path, map_location: Any) -> Any:
    try:
        return torch_module.load(path, map_location=map_location, weights_only=True)
    except TypeError:
        return torch_module.load(path, map_location=map_location)


def create_model(romav2_root: Path, weights_path: Path, setting: str):
    if not weights_path.is_file():
        raise FileNotFoundError(f"missing RoMaV2 weight file: {weights_path}")

    sys.path.insert(0, str(romav2_root / "src"))
    import torch
    from romav2 import RoMaV2
    from romav2.device import device

    original_loader = torch.hub.load_state_dict_from_url

    def local_loader(url: str, *args: Any, **kwargs: Any) -> Any:
        filename = url.rsplit("/", 1)[-1]
        if filename != "romav2.0.1.pt":
            raise FileNotFoundError(f"no local weight for {url}")
        map_location = kwargs.get("map_location", "cpu")
        return load_local_weights(torch, weights_path, map_location)

    torch.hub.load_state_dict_from_url = local_loader
    try:
        model = RoMaV2(RoMaV2.Cfg(setting=setting, compile=False))
    finally:
        torch.hub.load_state_dict_from_url = original_loader
    timings = {"extraction": 0.0, "matching": 0.0, "_current_extraction": 0.0}
    original_extract = model.f.forward
    original_forward = model.forward

    def sync_device() -> None:
        if device.type == "cuda":
            torch.cuda.synchronize(device)

    def timed_extract(*args: Any, **kwargs: Any) -> Any:
        sync_device()
        start = time.perf_counter()
        result = original_extract(*args, **kwargs)
        sync_device()
        elapsed = time.perf_counter() - start
        timings["extraction"] += elapsed
        timings["_current_extraction"] += elapsed
        return result

    def timed_forward(*args: Any, **kwargs: Any) -> Any:
        timings["_current_extraction"] = 0.0
        sync_device()
        start = time.perf_counter()
        result = original_forward(*args, **kwargs)
        sync_device()
        elapsed = time.perf_counter() - start
        timings["matching"] += max(0.0, elapsed - timings["_current_extraction"])
        return result

    model.f.forward = timed_extract
    model.forward = timed_forward
    return torch, model, device, timings


def read_image_sizes(
    dataset: Path, frame_count: int, extension: str
) -> tuple[list[Path], list[tuple[int, int]]]:
    from PIL import Image

    image_paths: list[Path] = []
    image_sizes: list[tuple[int, int]] = []
    for frame_id in range(frame_count):
        image_path = dataset / f"{frame_id}{extension}"
        if not image_path.is_file():
            raise FileNotFoundError(f"image does not exist: {image_path}")
        with Image.open(image_path) as image:
            image_sizes.append((image.width, image.height))
        image_paths.append(image_path)
    return image_paths, image_sizes


def main() -> int:
    args = parse_args()
    if args.num_matches <= 0:
        raise ValueError("--num-matches must be positive")

    dataset = args.dataset.resolve()
    output_dir = args.output_dir.resolve()
    pairs_path = (args.pairs or output_dir / "pairs.txt").resolve()
    camera_path = (args.camera or dataset / "cam_0.txt").resolve()
    features_path = output_dir / "features.txt"
    matches_path = output_dir / "rawmatches.txt"
    epipolar_path = output_dir / "epipolar.txt"
    relpose_path = output_dir / "relPose.txt"
    romav2_root = args.romav2_root.resolve()
    weights_path = (args.weights or romav2_root / "weights" / "romav2.0.1.pt").resolve()

    if not dataset.is_dir():
        raise FileNotFoundError(f"dataset directory does not exist: {dataset}")
    if not pairs_path.is_file():
        raise FileNotFoundError(f"pairs file does not exist: {pairs_path}")
    if not camera_path.is_file():
        raise FileNotFoundError(f"camera file does not exist: {camera_path}")
    if not (romav2_root / "src" / "romav2").is_dir():
        raise FileNotFoundError(f"invalid RoMaV2 source directory: {romav2_root}")

    frame_count, pairs = read_pairs(pairs_path)
    camera = read_camera(camera_path)
    extension = args.image_extension if args.image_extension.startswith(".") else "." + args.image_extension
    image_paths, image_sizes = read_image_sizes(dataset, frame_count, extension)
    features: list[list[tuple[float, float]]] = [[] for _ in range(frame_count)]
    pair_matches: list[tuple[int, int, list[tuple[int, int]]]] = []

    if pairs:
        torch, model, device, timings = create_model(romav2_root, weights_path, args.setting)
        print(f"[romav2] device={device}, setting={args.setting}")
        with torch.inference_mode():
            for pair_index, (id1, id2) in enumerate(pairs):
                predictions = model.match(image_paths[id1], image_paths[id2])
                candidate_count = predictions["warp_AB"][0].numel() // 2
                if model.bidirectional:
                    candidate_count *= 2
                sample_count = min(args.num_matches, candidate_count // 4)
                sampled, _, _, _ = model.sample(predictions, sample_count)
                valid = torch.isfinite(sampled).all(dim=-1) & sampled.abs().le(1).all(dim=-1)
                sampled = sampled[valid]
                width1, height1 = image_sizes[id1]
                width2, height2 = image_sizes[id2]
                points1, points2 = model.to_pixel_coordinates(
                    sampled, height1, width1, height2, width2
                )
                points1 = points1.detach().cpu().tolist()
                points2 = points2.detach().cpu().tolist()

                offset1 = len(features[id1])
                offset2 = len(features[id2])
                features[id1].extend((float(x), float(y)) for x, y in points1)
                features[id2].extend((float(x), float(y)) for x, y in points2)
                matches = [
                    (offset1 + index, offset2 + index)
                    for index in range(len(points1))
                ]
                pair_matches.append((id1, id2, matches))
                print(
                    f"[romav2] matched {pair_index + 1}/{len(pairs)}: "
                    f"{id1}{extension} {id2}{extension}, matches={len(matches)}"
                )
                del predictions, sampled, points1, points2

        print(
            f"[romav2] extraction total: {timings['extraction'] * 1e3:.1f} ms; "
            f"matching total: {timings['matching'] * 1e3:.1f} ms"
        )

    write_features(features_path, features, image_sizes, camera)
    write_matches(matches_path, pair_matches)
    print(f"[romav2] wrote {features_path}")
    print(f"[romav2] wrote {matches_path}")

    if args.filter or args.epipolar:
        print("[romav2] RANSAC geometric verification ...")
        model_info, filtered = filter_and_verify_matches(
            features, pair_matches, camera, image_sizes,
            ransac_threshold=args.ransac_threshold, verbose=True,
        )
        print(f"[romav2] verified {len(filtered)}/{len(pair_matches)} pairs after RANSAC")

        write_epipolar_text(epipolar_path, features, image_sizes, camera,
                            filtered, model_info)
        write_rel_pose_text(relpose_path, frame_count, filtered, model_info)
        print(f"[romav2] wrote {epipolar_path}")
        print(f"[romav2] wrote {relpose_path}")

    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as error:
        print(f"[romav2] error: {error}", file=sys.stderr)
        raise SystemExit(1)
