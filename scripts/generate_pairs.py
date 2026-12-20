"""Generate frame pair files for feature-matching scripts.

Produces pairs.txt in PairTextVersion 1 format, compatible with
lightglue_feature_match.py and romav2_feature_match.py.

Pairing strategies mirror C++ PairGeneratorTex:
  --mode seq     : sequential (frames within nn_range)
  --mode window  : sliding window (all pairs in a window)

Usage:
  python ImageProcess_LYJ/scripts/generate_pairs.py --dataset ./tex --frame-count 10 --output tmp/
  python ImageProcess_LYJ/scripts/generate_pairs.py --dataset ./tex --frame-count 10 --mode window --window-size 5
"""

from __future__ import annotations

import argparse
from pathlib import Path


def generate_sequential(frame_count: int, nn_range: int = 2) -> list[tuple[int, int]]:
    """Sequential pairs: each frame pairs with the next N frames."""
    pairs: list[tuple[int, int]] = []
    seen: set[tuple[int, int]] = set()
    for i in range(frame_count):
        for j in range(i + 1, min(frame_count, i + nn_range + 1)):
            pair = (min(i, j), max(i, j))
            if pair not in seen:
                seen.add(pair)
                pairs.append(pair)
    return pairs


def generate_window(frame_count: int, window_size: int = 5) -> list[tuple[int, int]]:
    """Sliding window: all pairs within each window."""
    pairs: list[tuple[int, int]] = []
    seen: set[tuple[int, int]] = set()
    for start in range(frame_count):
        end = min(frame_count, start + window_size)
        for i in range(start, end):
            for j in range(i + 1, end):
                pair = (min(i, j), max(i, j))
                if pair not in seen:
                    seen.add(pair)
                    pairs.append(pair)
    return pairs


def write_pairs(path: Path, frame_count: int, pairs: list[tuple[int, int]]) -> None:
    lines = [
        "PairTextVersion 1",
        f"FrameSize {frame_count}",
        f"PairSize {len(pairs)}",
    ]
    for id1, id2 in pairs:
        lines.append(f"id1 {id1} id2 {id2}")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Generate frame pair files for feature-matching scripts."
    )
    parser.add_argument("--dataset", type=Path, required=True,
                        help="Image directory (used to count .jpg files or specify --frame-count)")
    parser.add_argument("--frame-count", type=int, default=0,
                        help="Number of frames (0=auto-detect from .jpg files)")
    parser.add_argument("--output", type=Path, default=Path("tmp"),
                        help="Output directory for pairs.txt")
    parser.add_argument("--image-extension", default=".jpg")
    parser.add_argument("--mode", choices=("seq", "window"), default="seq")
    parser.add_argument("--nn-range", type=int, default=2,
                        help="Sequential range (C++ nnSeq, default: 2)")
    parser.add_argument("--window-size", type=int, default=5,
                        help="Window size for window mode (default: 5)")
    parser.add_argument("--skip", type=int, default=0,
                        help="Skip first N frames")
    args = parser.parse_args()

    dataset = args.dataset.resolve()
    if not dataset.is_dir():
        raise FileNotFoundError(f"dataset directory does not exist: {dataset}")

    ext = args.image_extension
    if not ext.startswith("."):
        ext = "." + ext

    frame_count = args.frame_count
    if frame_count <= 0:
        # Auto-detect from existing files
        max_id = -1
        for path in dataset.iterdir():
            if path.suffix.lower() == ext and path.stem.isdigit():
                max_id = max(max_id, int(path.stem))
        frame_count = max_id + 1
        if frame_count <= 0:
            raise ValueError(f"no {ext} images found in {dataset}. Specify --frame-count.")
        print(f"[pairs] auto-detected {frame_count} frames ({dataset})\\{ext}")

    start = max(0, args.skip)
    if start > 0:
        print(f"[pairs] skipping first {start} frames")

    if args.mode == "seq":
        pairs = generate_sequential(frame_count - start, args.nn_range)
        print(f"[pairs] sequential mode, nn_range={args.nn_range}")
    else:
        pairs = generate_window(frame_count - start, args.window_size)
        print(f"[pairs] window mode, window_size={args.window_size}")

    # Offset pairs by skipped frames
    if start > 0:
        pairs = [(id1 + start, id2 + start) for id1, id2 in pairs]

    output_dir = args.output.resolve()
    pairs_path = output_dir / "pairs.txt"
    write_pairs(pairs_path, frame_count, pairs)

    print(f"[pairs] wrote {pairs_path}  ({frame_count} frames, {len(pairs)} pairs)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
