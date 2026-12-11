"""Ultralytics' COCO yolo11n, exported for Dukki's "things" detector.

    uv run --isolated --python 3.12 --with ultralytics --with onnx --with onnxslim \
        --with onnxruntime things_onnx.py --out out

No training: COCO already knows people, cats, dogs, chairs and pot plants. The model is exported
as it is, all 80 classes, at 320x320 with static shapes and no NMS in the graph, so its output is
one tensor `[1, 84, 2100]`: cx, cy, w, h, then 80 class scores, for 2100 candidate boxes. The
robot's decoder (`duck-detect` in microduck) reads that layout, and which of the 80 classes Dukki
reports is a setting on the robot (`[things_detector] classes`), not something baked in here.

The export flags are the ones Pollen's duck_detector uses for its detectors (opset 12, simplified,
static), so `things_rknn.py` can rescale the head the same way theirs does.

The weights are Ultralytics' YOLO11, under AGPL-3.0.
"""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--weights", default="yolo11n.pt")
    parser.add_argument("--imgsz", type=int, default=320)
    parser.add_argument("--out", type=Path, default=Path("out"))
    args = parser.parse_args()

    from ultralytics import YOLO

    yolo = YOLO(args.weights)
    names = yolo.names
    if len(names) != 80:
        raise SystemExit(f"expected COCO's 80 classes, got {len(names)}")

    path = yolo.export(
        format="onnx", imgsz=args.imgsz, opset=12, simplify=True, dynamic=False, nms=False
    )
    args.out.mkdir(parents=True, exist_ok=True)
    onnx = args.out / "things_detect.onnx"
    shutil.move(path, onnx)
    # The class names in the model's own order, one a line: what the robot's table of names is
    # checked against.
    (args.out / "things_detect.names").write_text(
        "\n".join(names[index] for index in range(len(names))) + "\n"
    )
    print(f"onnx -> {onnx}")


if __name__ == "__main__":
    main()
