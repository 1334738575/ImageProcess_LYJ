from __future__ import annotations

import argparse
import sys
import time
from contextlib import nullcontext
from pathlib import Path
from typing import Any

import numpy as np

from epipolar_utils import (
    filter_and_verify_matches,
    write_epipolar_text,
    write_rel_pose_text,
)


def parse_args() -> argparse.Namespace:
    repo_root = Path(__file__).resolve().parents[1] / "thirdParty"
    parser = argparse.ArgumentParser(
        description="Extract SuperPoint features and match pairs with LightGlue."
    )
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, default=Path("tmp"))
    parser.add_argument("--pairs", type=Path)
    parser.add_argument("--camera", type=Path)
    parser.add_argument("--lightglue-root", type=Path, default=repo_root / "SP_LG")
    parser.add_argument("--device", choices=("auto", "cuda", "cpu", "vulkan"), default="auto",
                        help="SuperPoint device. Vulkan also selects Vulkan LightGlue by default.")
    parser.add_argument("--matcher", choices=("torch", "vulkan"),
                        help="Override the LightGlue inference backend.")
    parser.add_argument("--vulkan-dir", type=Path, help="Directory with the Vulkan library, SPIR-V and weights")
    parser.add_argument("--vulkan-layers", type=int, choices=range(1, 10), default=9,
                        help="Maximum transformer layers for Vulkan inference")
    parser.add_argument("--max-keypoints", type=int, default=8192)
    parser.add_argument("--resize", type=int, default=1024)
    parser.add_argument("--filter-threshold", type=float, default=0.1)
    parser.add_argument("--image-extension", default=".jpg")
    parser.add_argument("--filter", action="store_true",
                        help="Run RANSAC essential-matrix verification and filter outliers")
    parser.add_argument("--ransac-threshold", type=float, default=1.0,
                        help="RANSAC inlier threshold in pixels (default: 1.0)")
    parser.add_argument("--epipolar", action="store_true",
                        help="Also write combined epipolar.txt + relPose.txt")
    args = parser.parse_args()
    if args.matcher is None:
        args.matcher = "vulkan" if args.device == "vulkan" else "torch"
    return args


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


def read_camera(path: Path) -> tuple[str, list[float]]:
    model = "pinhole"
    values: list[float] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        fields = line.replace("=", " ").replace(",", " ").split()
        if not fields:
            continue
        head = fields[0].lower()
        if head in {"width", "height"}:
            continue
        if head in {"model", "camera_model"} and len(fields) >= 2:
            model = fields[1].lower()
            continue
        if head in {"fisheye", "pinhole"}:
            model = head
            for token in fields[1:]:
                try:
                    values.append(float(token))
                except ValueError:
                    pass
            continue
        if head in {"params", "camera_params"}:
            values.clear()
            for token in fields[1:]:
                try:
                    values.append(float(token))
                except ValueError:
                    pass
            continue
        if head in {"fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4"} and len(fields) >= 2:
            try:
                values.append(float(fields[-1]))
            except ValueError:
                pass
            continue
        for token in fields:
            try:
                values.append(float(token))
            except ValueError:
                pass

    if len(values) == 4:
        model = "pinhole"
    elif len(values) == 8:
        model = "fisheye"
    else:
        raise ValueError(f"expected 4 or 8 camera parameters in {path}")
    return model, values


def load_state_dict(torch_module: Any, path: Path) -> dict[str, Any]:
    try:
        return torch_module.load(path, map_location="cpu", weights_only=True)
    except TypeError:
        return torch_module.load(path, map_location="cpu")


def torch_models(lightglue_root, device, max_keypoints, threshold, backend):
    weights_dir = lightglue_root / "weights"
    import torch
    from lightglue import LightGlue, SuperPoint

    original_loader = torch.hub.load_state_dict_from_url

    def local_loader(url: str, *args: Any, **kwargs: Any) -> dict[str, Any]:
        filename = url.rsplit("/", 1)[-1]
        path = weights_dir / filename
        if not path.is_file():
            raise FileNotFoundError(f"no local weight for {url}: {path}")
        return load_state_dict(torch, path)

    torch.hub.load_state_dict_from_url = local_loader
    extractor = matcher = None
    try:
        if device != "vulkan":
            extractor = SuperPoint(max_num_keypoints=max_keypoints).eval().to(device)
        if backend == "torch":
            target = "cpu" if device == "vulkan" else device
            matcher = LightGlue(features="superpoint", filter_threshold=threshold).eval().to(target)
    finally:
        torch.hub.load_state_dict_from_url = original_loader
    return torch, extractor, matcher


def create_models(lightglue_root: Path, device: Any, max_keypoints: int, threshold: float,
                  *, backend="torch", vulkan_dir=None, vulkan_layers=9):
    if max_keypoints <= 0:
        raise ValueError("--max-keypoints must be positive")
    torch = None
    if device != "vulkan" or backend == "torch":
        torch, extractor, matcher = torch_models(lightglue_root, device, max_keypoints, threshold, backend)
    if device == "vulkan" or backend == "vulkan":
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "thirdParty"))
    if device == "vulkan":
        from lightglue_vulkan import VulkanSuperPoint

        extractor = VulkanSuperPoint(vulkan_dir, max_keypoints=max_keypoints)
        print(f"[superpoint] Vulkan device {extractor.device}")
    if backend == "vulkan":
        from lightglue_vulkan import VulkanLightGlue

        matcher = VulkanLightGlue(vulkan_dir, max_layers=vulkan_layers, filter_threshold=threshold)
        print(f"[lightglue] Vulkan device {matcher.device}, max layers {vulkan_layers}")
    return torch, extractor, matcher


def cpu_feature(torch_module: Any, feature: dict[str, Any]) -> dict[str, Any]:
    return {
        key: value.detach().cpu() if isinstance(value, torch_module.Tensor) else value
        for key, value in feature.items()
    }


def device_feature(torch_module: Any, feature: dict[str, Any], device: Any) -> dict[str, Any]:
    return {
        key: value.to(device) if isinstance(value, torch_module.Tensor) else value
        for key, value in feature.items()
    }


def read_rgb(path: Path):
    # Some Windows OpenCV builds cannot open UTF-8 paths through imread.
    import cv2
    bgr = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)
    if bgr is None:
        raise OSError(f"Could not decode image {path}")
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def load_frame(path: Path):
    from lightglue.utils import numpy_image_to_torch

    return numpy_image_to_torch(read_rgb(path))


def atomic_write(path: Path, contents: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    with temporary.open("w", encoding="utf-8", newline="\n") as file:
        file.write(contents)
    temporary.replace(path)


def write_features(
    path: Path,
    features: list[dict[str, Any]],
    image_sizes: list[tuple[int, int]],
    camera_model: str,
    camera_params: list[float],
) -> list[list[tuple[float, float]]]:
    """Write features.txt and return keypoint list for later epipolar output."""
    kp_list: list[list[tuple[float, float]]] = []
    lines = ["FeatureTextVersion 3", f"FrameSize {len(features)}"]
    for frame_id, feature in enumerate(features):
        width, height = image_sizes[frame_id]
        keypoints = np.asarray(feature["keypoints"][0])
        pts = [(float(keypoints[i, 0]), float(keypoints[i, 1])) for i in range(len(keypoints))]
        kp_list.append(pts)
        lines.append(f"fid {frame_id}")
        lines.append(
            f"camera {camera_model} {width} {height} {len(camera_params)} "
            + " ".join(f"{value:.17g}" for value in camera_params)
        )
        lines.append(f"kpSize {len(keypoints)}")
        lines.extend(f"{point[0]:.9g} {point[1]:.9g}" for point in keypoints)
    atomic_write(path, "\n".join(lines) + "\n")
    return kp_list


def write_matches(path: Path, pair_matches: list[tuple[int, int, Any]]) -> None:
    lines = ["RawMatchTextVersion 2", f"PairSize {len(pair_matches)}"]
    for id1, id2, matches in pair_matches:
        matches_array = np.asarray(matches)
        lines.append(f"id1 {id1} id2 {id2}")
        lines.append(f"matchSize {len(matches_array)}")
        lines.extend(f"{int(match[0])} {int(match[1])}" for match in matches_array)
    atomic_write(path, "\n".join(lines) + "\n")


def main() -> int:
    args = parse_args()
    dataset = args.dataset.resolve()
    output_dir = args.output_dir.resolve()
    pairs_path = (args.pairs or output_dir / "pairs.txt").resolve()
    camera_path = (args.camera or dataset / "cam_0.txt").resolve()
    features_path = output_dir / "features.txt"
    matches_path = output_dir / "rawmatches.txt"
    epipolar_path = output_dir / "epipolar.txt"
    relpose_path = output_dir / "relPose.txt"

    if not dataset.is_dir():
        raise FileNotFoundError(f"dataset directory does not exist: {dataset}")
    if not pairs_path.is_file():
        raise FileNotFoundError(f"pairs file does not exist: {pairs_path}")
    frame_count, pairs = read_pairs(pairs_path)
    camera_model, camera_params = read_camera(camera_path)

    lightglue_root = args.lightglue_root.resolve()
    sys.path.insert(0, str(lightglue_root))
    device = args.device
    if device != "vulkan":
        import torch

        if args.device == "cuda" and not torch.cuda.is_available():
            raise RuntimeError("CUDA was requested but is not available")
        if device == "auto":
            device = "cuda" if torch.cuda.is_available() else "cpu"

    torch, extractor, matcher = create_models(
        lightglue_root, device, args.max_keypoints, args.filter_threshold,
        backend=args.matcher, vulkan_dir=args.vulkan_dir, vulkan_layers=args.vulkan_layers,
    )
    resize = None if args.resize <= 0 else args.resize
    extension = args.image_extension if args.image_extension.startswith(".") else "." + args.image_extension
    features: list[dict[str, Any]] = []
    image_sizes: list[tuple[int, int]] = []
    extraction_total = 0.0
    matching_total = 0.0

    def sync_device() -> None:
        if device == "cuda":
            torch.cuda.synchronize(device)

    with torch.inference_mode() if torch is not None else nullcontext():
        for frame_id in range(frame_count):
            image_path = dataset / f"{frame_id}{extension}"
            image = read_rgb(image_path) if device == "vulkan" else load_frame(image_path)
            sync_device()
            start = time.perf_counter()
            if device == "vulkan":
                feature = extractor.extract(image, resize=resize)
            else:
                feature = extractor.extract(image.to(device), resize=resize)
            sync_device()
            extraction_total += time.perf_counter() - start
            if device != "vulkan":
                feature = cpu_feature(torch, feature)
            elif args.matcher == "torch":
                feature = {key: torch.from_numpy(value) for key, value in feature.items()}
            features.append(feature)
            image_sizes.append(tuple(map(int, feature["image_size"][0])))
            print(f"[lightglue] extracted {frame_id + 1}/{frame_count}: {image_path.name}")

        pair_matches: list[tuple[int, int, Any]] = []
        for pair_index, (id1, id2) in enumerate(pairs):
            sync_device()
            start = time.perf_counter()
            if args.matcher == "vulkan":
                matches, _, _ = matcher.match(features[id1], features[id2])
            else:
                target = "cpu" if device == "vulkan" else device
                prediction = matcher(
                    {
                        "image0": device_feature(torch, features[id1], target),
                        "image1": device_feature(torch, features[id2], target),
                    }
                )
                matches = prediction["matches"][0].detach().cpu()
            sync_device()
            matching_total += time.perf_counter() - start
            pair_matches.append((id1, id2, matches))
            print(
                f"[lightglue] matched {pair_index + 1}/{len(pairs)}: "
                f"{id1}{extension} {id2}{extension}, matches={len(matches)}"
            )

    print(
        f"[lightglue] extraction total: {extraction_total * 1e3:.1f} ms; "
        f"matching total: {matching_total * 1e3:.1f} ms"
    )

    kp_list = write_features(features_path, features, image_sizes, camera_model, camera_params)
    write_matches(matches_path, pair_matches)
    print(f"[lightglue] wrote {features_path}")
    print(f"[lightglue] wrote {matches_path}")

    if args.filter or args.epipolar:
        print("[lightglue] RANSAC geometric verification ...")
        raw_matches: list[tuple[int, int, list[tuple[int, int]]]] = []
        for id1, id2, matches in pair_matches:
            m = np.asarray(matches)
            raw_matches.append((id1, id2, [(int(m[i, 0]), int(m[i, 1])) for i in range(len(m))]))

        model_info, filtered = filter_and_verify_matches(
            kp_list, raw_matches, tuple(camera_params[:4]), image_sizes,
            ransac_threshold=args.ransac_threshold, verbose=True,
        )
        print(f"[lightglue] verified {len(filtered)}/{len(raw_matches)} pairs after RANSAC")

        write_epipolar_text(epipolar_path, kp_list, image_sizes, camera_model,
                            camera_params, filtered, model_info)
        write_rel_pose_text(relpose_path, frame_count, filtered, model_info)
        print(f"[lightglue] wrote {epipolar_path}")
        print(f"[lightglue] wrote {relpose_path}")

    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as error:
        print(f"[lightglue] error: {error}", file=sys.stderr)
        raise SystemExit(1)
