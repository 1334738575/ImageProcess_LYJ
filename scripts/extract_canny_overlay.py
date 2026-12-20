import argparse
from pathlib import Path

import cv2
import numpy as np


LOW_THRESHOLD = 50
HIGH_THRESHOLD = 150


def read_image(path: Path) -> np.ndarray:
    data = np.fromfile(path, dtype=np.uint8)
    image = cv2.imdecode(data, cv2.IMREAD_COLOR)
    if image is None:
        raise RuntimeError(f"无法读取图像: {path}")
    return image


def write_image(path: Path, image: np.ndarray) -> None:
    ok, encoded = cv2.imencode(path.suffix, image)
    if not ok:
        raise RuntimeError(f"无法编码图像: {path}")
    encoded.tofile(path)


def main() -> None:
    parser = argparse.ArgumentParser(description="Extract Canny edges and overlays from BMP files.")
    parser.add_argument("directory", type=Path)
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    source_dir = args.directory
    output_dir = args.output_dir or source_dir / "canny_overlay"
    if not source_dir.is_dir():
        raise FileNotFoundError(source_dir)

    output_dir.mkdir(parents=True, exist_ok=True)
    images = sorted(source_dir.glob("*.bmp"), key=lambda p: p.name)
    if not images:
        raise FileNotFoundError(f"目录中没有 BMP 图像: {source_dir}")

    for source in images:
        image = read_image(source)
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(blurred, LOW_THRESHOLD, HIGH_THRESHOLD)

        # Use red edge pixels so the Canny response remains visible over the source image.
        edge_layer = np.zeros_like(image)
        edge_layer[edges > 0] = (0, 0, 255)
        overlay = cv2.addWeighted(image, 0.85, edge_layer, 0.9, 0)

        write_image(output_dir / f"{source.stem}_canny.png", edges)
        write_image(output_dir / f"{source.stem}_canny_overlay.png", overlay)

    print(f"processed={len(images)}")
    print(f"thresholds={LOW_THRESHOLD},{HIGH_THRESHOLD}")
    print(f"output={output_dir}")


if __name__ == "__main__":
    main()
