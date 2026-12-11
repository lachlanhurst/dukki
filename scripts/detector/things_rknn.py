"""ONNX to RKNN for Dukki's NPU (RK3576), quantised to INT8 and checked before it reaches the robot.

    uv run --isolated --python 3.12 --with "rknn-toolkit2==2.3.2" --with pillow \
        --with onnxruntime --with "setuptools<81" --with "onnx==1.16.1" \
        things_rknn.py out/things_detect.onnx --calibration data/calibration --check data/check

Linux x86-64 only (the toolkit's wheels), so this runs on blackbox, not on the Mac.

Adapted from `scripts/to_rknn.py` in pollen-robotics/duck_detector (Apache-2.0), which does this
for the one-class duck and person detectors on the RK3566. What is different here: the target is
the RK3576, the head has 80 class rows instead of one, and the check compares the quantised model
with the float one class by class.

Three things are done, in the order they can go wrong:

1. The box rows are rescaled to fractions of the input. The head is one tensor and INT8 gives a
   tensor one scale: with boxes in pixels (up to about 450) a step is about 1.8 and every score
   rounds to 0 or 1. One constant in the graph, the strides, is divided by the input side, so
   boxes and scores share a range of 0 to about 1.4. The robot's decoder tells fractions from
   pixels by the data.
2. The model is quantised against real pictures (`--calibration`, any folder of JPEGs or PNGs),
   letterboxed the way the robot letterboxes its frames.
3. The quantised model is run on the toolkit's simulator over `--check` and compared with the
   float model: how many of the float model's detections it keeps, with the same class and at
   least half the box overlapping. A conversion that succeeds and sees nothing looks the same as
   one that worked until the robot ignores a cat.
"""

from __future__ import annotations

import argparse
import json
import random
import sys
import tempfile
from collections import Counter
from pathlib import Path

from PIL import Image

INPUT = 320
MEAN = [[0.0, 0.0, 0.0]]
STD = [[255.0, 255.0, 255.0]]
# The SoC on Dukki's Radxa CM4.
TARGET = "rk3576"
# Letterbox grey, as ultralytics and the robot's sampler pad.
PAD = (114, 114, 114)
PICTURES = ("*.jpg", "*.jpeg", "*.png")


def pictures(folder: Path) -> list[Path]:
    found: list[Path] = []
    for pattern in PICTURES:
        found += folder.rglob(pattern)
    return sorted(found)


def letterbox(image: Image.Image, size: int = INPUT) -> Image.Image:
    scale = min(size / image.width, size / image.height)
    width = max(1, round(image.width * scale))
    height = max(1, round(image.height * scale))
    canvas = Image.new("RGB", (size, size), PAD)
    canvas.paste(image.resize((width, height)), ((size - width) // 2, (size - height) // 2))
    return canvas


def calibration_set(frames: list[Path], directory: Path, count: int) -> Path:
    random.seed(0)
    chosen = random.sample(frames, min(count, len(frames)))
    lines = []
    for index, frame in enumerate(chosen):
        path = directory / f"calib_{index:04d}.jpg"
        letterbox(Image.open(frame).convert("RGB")).save(path, quality=95)
        lines.append(str(path))
    listing = directory / "calibration.txt"
    listing.write_text("\n".join(lines) + "\n")
    print(f"calibration: {len(chosen)} pictures")
    return listing


def normalised(onnx_path: Path, out: Path) -> Path:
    """A copy of the model whose box rows are fractions of the input.

    YOLO11's head ends `Concat(Mul(boxes, strides), Sigmoid(scores))`; `strides` is a constant of
    8, 16 and 32 that turns grid units into pixels. Dividing it by the input side makes the same
    `Mul` produce fractions, with no node added.
    """
    import numpy as np
    import onnx
    from onnx import numpy_helper

    model = onnx.load(str(onnx_path))
    graph = model.graph
    producer = {name: node for node in graph.node for name in node.output}
    initializers = {tensor.name: tensor for tensor in graph.initializer}
    final = producer[graph.output[0].name]
    boxes = producer.get(final.input[0]) if final.op_type == "Concat" else None

    name, tensor = None, None
    if boxes is not None and boxes.op_type == "Mul":
        for candidate in boxes.input:
            node = producer.get(candidate)
            if node is not None and node.op_type == "Constant":
                name = candidate
                tensor = next(attr for attr in node.attribute if attr.name == "value").t
                break
            if candidate in initializers:
                name, tensor = candidate, initializers[candidate]
                break
    if tensor is None:
        raise SystemExit(
            "the head does not end Concat(Mul(boxes, strides), scores): a different export, "
            "and the box rows cannot be rescaled here"
        )
    users = sum(name in node.input for node in graph.node)
    if users != 1:
        raise SystemExit(f"the stride constant has {users} users; rescaling it would change them")
    array = numpy_helper.to_array(tensor).astype(np.float32) / INPUT
    tensor.CopyFrom(numpy_helper.from_array(array, tensor.name))
    onnx.save(model, str(out))
    return out


Box = tuple[float, float, float, float]
Found = tuple[float, int, Box]


def decode(output, threshold: float) -> list[Found]:
    """The head as the robot reads it: `(1, 4 + classes, N)`, the best class of each candidate,
    then one box kept per cluster whatever the classes in it (the robot names a thing once)."""
    import numpy as np

    array = np.array(output, dtype=np.float32)
    array = array.reshape(array.shape[-2], array.shape[-1]).copy()
    if array[0].max() <= 4.0:  # fractions: anchor centres never pass about 1, pixels reach 316
        array[:4] *= INPUT
    best = array[4:].argmax(axis=0)
    score = array[4:].max(axis=0)
    found: list[Found] = []
    for index in np.nonzero(score >= threshold)[0]:
        cx, cy, w, h = (float(v) for v in array[:4, index])
        found.append(
            (float(score[index]), int(best[index]), (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2))
        )
    found.sort(key=lambda item: -item[0])
    kept: list[Found] = []
    for item in found:
        if all(iou(item[2], other[2]) < 0.5 for other in kept):
            kept.append(item)
    return kept


def iou(a: Box, b: Box) -> float:
    x0, y0 = max(a[0], b[0]), max(a[1], b[1])
    x1, y1 = min(a[2], b[2]), min(a[3], b[3])
    overlap = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    area = lambda r: (r[2] - r[0]) * (r[3] - r[1])  # noqa: E731
    union = area(a) + area(b) - overlap
    return overlap / union if union > 0 else 0.0


def matched(float_found: list[Found], quantised: list[Found]) -> list[Found]:
    """The float detections the quantised model also has: same class, half the box shared."""
    remaining, kept = list(quantised), []
    for item in float_found:
        overlaps = [iou(item[2], other[2]) if other[1] == item[1] else 0.0 for other in remaining]
        if overlaps and max(overlaps) >= 0.5:
            remaining.pop(overlaps.index(max(overlaps)))
            kept.append(item)
    return kept


def main() -> None:
    parser = argparse.ArgumentParser(description="Quantise the things detector for Dukki's NPU.")
    parser.add_argument("onnx", type=Path)
    parser.add_argument("--out", type=Path, default=None, help="default: beside the onnx")
    parser.add_argument("--calibration", type=Path, required=True, help="a folder of pictures")
    parser.add_argument("--count", type=int, default=200, help="pictures to quantise against")
    parser.add_argument("--check", type=Path, default=None, help="a folder of pictures to compare on")
    parser.add_argument("--check-count", type=int, default=300)
    parser.add_argument("--threshold", type=float, default=0.4)
    parser.add_argument("--names", type=Path, default=None, help="default: <onnx stem>.names")
    parser.add_argument("--report", type=Path, default=None, help="write the comparison as JSON")
    args = parser.parse_args()

    out = args.out or args.onnx.with_suffix(".rknn")
    names_file = args.names or args.onnx.with_suffix(".names")
    names = names_file.read_text().split("\n") if names_file.exists() else []
    name = lambda index: names[index] if index < len(names) and names[index] else str(index)  # noqa: E731

    frames = pictures(args.calibration)
    if not frames:
        raise SystemExit(f"no pictures under {args.calibration} to calibrate against")

    from rknn.api import RKNN

    with tempfile.TemporaryDirectory() as work:
        listing = calibration_set(frames, Path(work), args.count)
        npu_onnx = normalised(args.onnx, Path(work) / "normalised.onnx")

        rknn = RKNN(verbose=False)
        rknn.config(mean_values=MEAN, std_values=STD, target_platform=TARGET)
        if rknn.load_onnx(model=str(npu_onnx)) != 0:
            raise SystemExit("could not load the onnx")
        print(f"building int8 for {TARGET} ...")
        if rknn.build(do_quantization=True, dataset=str(listing)) != 0:
            raise SystemExit("the quantised build failed")
        if rknn.export_rknn(str(out)) != 0:
            raise SystemExit("could not write the rknn")
        print(f"{out}  ({out.stat().st_size / 1e6:.1f} MB)")

        if args.check is None:
            rknn.release()
            return
        if rknn.init_runtime() != 0:
            print("no simulator runtime; skipping the check", file=sys.stderr)
            return

        import numpy as np
        import onnxruntime

        random.seed(1)
        to_check = pictures(args.check)
        to_check = random.sample(to_check, min(args.check_count, len(to_check)))
        session = onnxruntime.InferenceSession(str(args.onnx), providers=["CPUExecutionProvider"])
        found: Counter[int] = Counter()
        kept: Counter[int] = Counter()
        extra = 0
        int8_scores: list[float] = []
        for frame in to_check:
            image = np.asarray(letterbox(Image.open(frame).convert("RGB")), dtype=np.uint8)
            quantised = decode(
                rknn.inference(inputs=[image[None]], data_format="nhwc")[0], args.threshold
            )
            batch = np.transpose(image.astype(np.float32) / 255.0, (2, 0, 1))[None, ...]
            floats = decode(
                session.run(None, {session.get_inputs()[0].name: batch})[0], args.threshold
            )
            both = matched(floats, quantised)
            for _, cls, _ in floats:
                found[cls] += 1
            for _, cls, _ in both:
                kept[cls] += 1
            extra += len(quantised) - len(both)
            int8_scores += [score for score, _, _ in quantised]
        rknn.release()

        total, total_kept = sum(found.values()), sum(kept.values())
        print(f"\ncheck on {len(to_check)} pictures at threshold {args.threshold}:")
        print(f"  float onnx found {total}; int8 rknn kept {total_kept} of them "
              f"({100 * total_kept / max(1, total):.0f} %), and has {extra} the float model has not")
        if int8_scores:
            print(f"  int8 scores {min(int8_scores):.2f}..{max(int8_scores):.2f}")
        print("  by class (float found, int8 kept):")
        for cls, count in found.most_common(25):
            print(f"    {name(cls):16s} {count:4d} {kept[cls]:4d}")
        if args.report:
            args.report.write_text(json.dumps({
                "pictures": len(to_check), "threshold": args.threshold, "found": total,
                "kept": total_kept, "extra": extra,
                "by_class": {name(c): [n, kept[c]] for c, n in found.most_common()},
            }, indent=1) + "\n")
        if total and total_kept < 0.85 * total:
            raise SystemExit(
                f"\nquantisation lost {total - total_kept} of {total} detections: "
                "do not put this .rknn on the robot"
            )


if __name__ == "__main__":
    main()
