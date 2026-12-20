from __future__ import annotations

import argparse
import sys
import time
from contextlib import nullcontext
from pathlib import Path
from typing import Any


def parse_args() -> argparse.Namespace:
    repo_root = Path(__file__).resolve().parents[1] / "thirdParty"
    parser = argparse.ArgumentParser(
        description="Extract XFeat sparse features and match image pairs."
    )
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, default=Path("tmp"))
    parser.add_argument("--pairs", type=Path)
    parser.add_argument("--camera", type=Path)
    parser.add_argument("--xfeat-root", type=Path, default=repo_root / "XFEAT")
    parser.add_argument("--weights", type=Path, help="XFeat .pt checkpoint, or packed .xfvk for Vulkan")
    parser.add_argument("--device", choices=("auto", "cuda", "cpu", "vulkan"), default="auto")
    parser.add_argument("--vulkan-dir", type=Path, help="Directory containing the Vulkan runtime and shaders")
    parser.add_argument("--max-keypoints", type=int, default=4096)
    parser.add_argument("--detection-threshold", type=float, default=0.05)
    parser.add_argument("--min-cossim", type=float, default=0.82)
    parser.add_argument("--image-extension", default=".jpg")
    parser.add_argument(
        "--filter",
        action="store_true",
        help="Run RANSAC essential-matrix verification and filter outliers",
    )
    parser.add_argument(
        "--ransac-threshold",
        type=float,
        default=1.0,
        help="RANSAC inlier threshold in pixels (default: 1.0)",
    )
    parser.add_argument(
        "--epipolar",
        action="store_true",
        help="Also write combined epipolar.txt + relPose.txt",
    )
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


def atomic_write(path: Path, contents: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    with temporary.open("w", encoding="utf-8", newline="\n") as file:
        file.write(contents)
    temporary.replace(path)


def load_state_dict(torch_module: Any, path: Path, map_location: Any) -> dict[str, Any]:
    try:
        return torch_module.load(path, map_location=map_location, weights_only=True)
    except TypeError:
        return torch_module.load(path, map_location=map_location)


def create_model(
    xfeat_root: Path,
    weights_path: Path,
    torch_module: Any,
    device: Any,
    max_keypoints: int,
    detection_threshold: float,
) -> Any:
    if not (xfeat_root / "modules" / "xfeat.py").is_file():
        raise FileNotFoundError(f"invalid XFeat source directory: {xfeat_root}")
    if not weights_path.is_file():
        raise FileNotFoundError(f"missing XFeat weight file: {weights_path}")

    sys.path.insert(0, str(xfeat_root))
    from modules.xfeat import XFeat  # type: ignore[import-not-found]

    original_cuda_available = torch_module.cuda.is_available
    if device.type == "cpu":
        torch_module.cuda.is_available = lambda: False
    try:
        model = XFeat(
            weights=None,
            top_k=max_keypoints,
            detection_threshold=detection_threshold,
        )
    finally:
        torch_module.cuda.is_available = original_cuda_available

    model.dev = device
    model.net.to(device)
    model.net.load_state_dict(load_state_dict(torch_module, weights_path, device))
    model.eval()
    return model


def cpu_feature(torch_module: Any, feature: dict[str, Any]) -> dict[str, Any]:
    return {
        key: value.detach().cpu() if isinstance(value, torch_module.Tensor) else value
        for key, value in feature.items()
    }


def read_rgb(path: Path) -> Any:
    from PIL import Image
    import numpy as np

    if not path.is_file():
        raise FileNotFoundError(f"image does not exist: {path}")

    with Image.open(path) as image:
        return np.asarray(image.convert("RGB"))


def load_image_tensor(path: Path, torch_module: Any) -> tuple[Any, tuple[int, int]]:
    import numpy as np

    array = read_rgb(path).astype(np.float32) / 255.0
    height, width = array.shape[:2]
    tensor = torch_module.from_numpy(array).permute(2, 0, 1).unsqueeze(0)
    return tensor, (width, height)


def write_features(
    path: Path,
    features: list[dict[str, Any]],
    image_sizes: list[tuple[int, int]],
    camera_model: str,
    camera_params: list[float],
) -> list[list[tuple[float, float]]]:
    keypoint_lists: list[list[tuple[float, float]]] = []
    lines = ["FeatureTextVersion 3", f"FrameSize {len(features)}"]
    for frame_id, feature in enumerate(features):
        width, height = image_sizes[frame_id]
        points = [(x, y) for x, y in feature["keypoints"].tolist()]
        keypoint_lists.append(points)
        lines.append(f"fid {frame_id}")
        lines.append(
            f"camera {camera_model} {width} {height} {len(camera_params)} "
            + " ".join(f"{value:.17g}" for value in camera_params)
        )
        lines.append(f"kpSize {len(points)}")
        lines.extend(f"{x:.9g} {y:.9g}" for x, y in points)
    atomic_write(path, "\n".join(lines) + "\n")
    return keypoint_lists


def write_matches(
    path: Path, pair_matches: list[tuple[int, int, list[tuple[int, int]]]]
) -> None:
    lines = ["RawMatchTextVersion 2", f"PairSize {len(pair_matches)}"]
    for id1, id2, matches in pair_matches:
        lines.append(f"id1 {id1} id2 {id2}")
        lines.append(f"matchSize {len(matches)}")
        lines.extend(f"{index1} {index2}" for index1, index2 in matches)
    atomic_write(path, "\n".join(lines) + "\n")


def main() -> int:
    args = parse_args()
    if args.max_keypoints <= 0:
        raise ValueError("--max-keypoints must be positive")

    dataset = args.dataset.resolve()
    output_dir = args.output_dir.resolve()
    pairs_path = (args.pairs or output_dir / "pairs.txt").resolve()
    camera_path = (args.camera or dataset / "cam_0.txt").resolve()
    features_path = output_dir / "features.txt"
    matches_path = output_dir / "rawmatches.txt"
    epipolar_path = output_dir / "epipolar.txt"
    relpose_path = output_dir / "relPose.txt"
    xfeat_root = args.xfeat_root.resolve()

    if not dataset.is_dir():
        raise FileNotFoundError(f"dataset directory does not exist: {dataset}")
    if not pairs_path.is_file():
        raise FileNotFoundError(f"pairs file does not exist: {pairs_path}")
    if not camera_path.is_file():
        raise FileNotFoundError(f"camera file does not exist: {camera_path}")

    frame_count, pairs = read_pairs(pairs_path)
    camera_model, camera_params = read_camera(camera_path)
    extension = args.image_extension if args.image_extension.startswith(".") else "." + args.image_extension

    vulkan = args.device == "vulkan"
    if vulkan:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "thirdParty"))
        from lightglue_vulkan import VulkanXFeat

        model = VulkanXFeat(args.vulkan_dir, weights=args.weights, max_keypoints=args.max_keypoints,
                            detection_threshold=args.detection_threshold)
        device = f"vulkan ({model.device})"
    else:
        import torch

        if args.device == "cuda" and not torch.cuda.is_available():
            raise RuntimeError("CUDA was requested but is not available")
        if args.device == "auto":
            device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        else:
            device = torch.device(args.device)

        weights_path = (args.weights or xfeat_root / "weights" / "xfeat.pt").resolve()
        model = create_model(xfeat_root, weights_path, torch, device, args.max_keypoints,
                             args.detection_threshold)
    print(f"[xfeat] device={device}, max_keypoints={args.max_keypoints}")

    features: list[dict[str, Any]] = []
    image_sizes: list[tuple[int, int]] = []
    extraction_total = 0.0
    matching_total = 0.0

    def sync_device() -> None:
        if not vulkan and device.type == "cuda":
            torch.cuda.synchronize(device)

    with nullcontext() if vulkan else torch.inference_mode():
        for frame_id in range(frame_count):
            image_path = dataset / f"{frame_id}{extension}"
            if vulkan:
                image = read_rgb(image_path)
                size = (image.shape[1], image.shape[0])
            else:
                image, size = load_image_tensor(image_path, torch)
            sync_device()
            start = time.perf_counter()
            if vulkan:
                feature = model.extract(image)
            else:
                feature = model.detectAndCompute(image.to(device), top_k=args.max_keypoints,
                                                 detection_threshold=args.detection_threshold)[0]
            sync_device()
            extraction_total += time.perf_counter() - start
            features.append(feature if vulkan else cpu_feature(torch, feature))
            image_sizes.append(size)
            print(
                f"[xfeat] extracted {frame_id + 1}/{frame_count}: "
                f"{image_path.name}, keypoints={len(feature['keypoints'])}"
            )

        pair_matches: list[tuple[int, int, list[tuple[int, int]]]] = []
        for pair_index, (id1, id2) in enumerate(pairs):
            desc1 = features[id1]["descriptors"]
            desc2 = features[id2]["descriptors"]
            if not vulkan:
                desc1, desc2 = desc1.to(device), desc2.to(device)
            if len(desc1) == 0 or len(desc2) == 0:
                matches: list[tuple[int, int]] = []
            else:
                sync_device()
                start = time.perf_counter()
                idx1, idx2 = model.match(desc1, desc2, min_cossim=args.min_cossim)
                sync_device()
                matching_total += time.perf_counter() - start
                matches = list(zip(idx1.tolist(), idx2.tolist()))
            pair_matches.append((id1, id2, matches))
            print(
                f"[xfeat] matched {pair_index + 1}/{len(pairs)}: "
                f"{id1}{extension} {id2}{extension}, matches={len(matches)}"
            )

    print(
        f"[xfeat] extraction total: {extraction_total * 1e3:.1f} ms; "
        f"matching total: {matching_total * 1e3:.1f} ms"
    )

    keypoint_lists = write_features(features_path, features, image_sizes, camera_model, camera_params)
    write_matches(matches_path, pair_matches)
    print(f"[xfeat] wrote {features_path}")
    print(f"[xfeat] wrote {matches_path}")

    if args.filter or args.epipolar:
        from epipolar_utils import (
            filter_and_verify_matches,
            write_epipolar_text,
            write_rel_pose_text,
        )

        print("[xfeat] RANSAC geometric verification ...")
        model_info, filtered = filter_and_verify_matches(
            keypoint_lists,
            pair_matches,
            tuple(camera_params[:4]),
            image_sizes,
            ransac_threshold=args.ransac_threshold,
            verbose=True,
        )
        print(f"[xfeat] verified {len(filtered)}/{len(pair_matches)} pairs after RANSAC")

        write_epipolar_text(epipolar_path, keypoint_lists, image_sizes, camera_model, camera_params, filtered, model_info)
        write_rel_pose_text(relpose_path, frame_count, filtered, model_info)
        print(f"[xfeat] wrote {epipolar_path}")
        print(f"[xfeat] wrote {relpose_path}")

    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as error:
        print(f"[xfeat] error: {error}", file=sys.stderr)
        raise SystemExit(1)
