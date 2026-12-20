import argparse
from pathlib import Path

import cv2
import numpy as np


def main() -> None:
    parser = argparse.ArgumentParser(description="Draw SIFT keypoints on an image.")
    parser.add_argument("source", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    source = args.source
    output = args.output or source.with_name(source.stem + "_sift_keypoints.png")
    output.parent.mkdir(exist_ok=True, parents=True)

    # Decode from bytes so paths containing Chinese characters work consistently on Windows.
    image = cv2.imdecode(np.fromfile(source, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise RuntimeError(f"Unable to read image: {source}")

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    keypoints, descriptors = cv2.SIFT_create().detectAndCompute(gray, None)
    visualization = image.copy()
    for keypoint in keypoints:
        center = tuple(round(value) for value in keypoint.pt)
        cv2.circle(visualization, center, radius=3, color=(0, 0, 255), thickness=-1, lineType=cv2.LINE_AA)

    success, encoded = cv2.imencode(".png", visualization)
    if not success:
        raise RuntimeError("Unable to encode output image")
    encoded.tofile(output)

    print(f"source={source}")
    print(f"image_size={image.shape[1]}x{image.shape[0]}")
    print(f"keypoints={len(keypoints)}")
    print(f"descriptor_shape={None if descriptors is None else descriptors.shape}")
    print(f"output={output}")


if __name__ == "__main__":
    main()
