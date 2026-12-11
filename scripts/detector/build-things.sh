#!/usr/bin/env bash
# Build Dukki's "things" detector: Ultralytics' COCO yolo11n at 320 px, as a float .onnx (the CPU
# fallback) and an INT8 .rknn for the RK3576's NPU. Run on blackbox (Linux x86-64; the RKNN
# toolkit has no Mac wheels), from a copy of this folder:
#
#   rsync -a scripts/detector/ lachlan@blackbox.local:not_work/dukki/detector/
#   ssh lachlan@blackbox.local 'cd ~/not_work/dukki/detector && ./build-things.sh'
#
# Output in out/: things_detect.rknn, things_detect.onnx, things_detect.names and check.json
# (how the quantised model compares with the float one). scripts/compute/push-detector.sh installs
# them on the robot.
#
# Pictures: quantisation is calibrated against data/calibration, and the quantised model is
# compared with the float one on data/check. With nothing there, COCO's own pictures are fetched:
# coco128 (128 training pictures, 7 MB) to calibrate, val2017 (5000, 780 MB) to check. Frames from
# Dukki's own camera belong in data/calibration/dukki/ (see docs/vision-setup.md): the ranges
# then come from what the robot sees, from the floor.
set -euo pipefail
cd "$(dirname "$0")"
[ -f "$HOME/not_work/dukki/env.sh" ] && . "$HOME/not_work/dukki/env.sh"
# Ultralytics keeps a settings file; here, not in ~/.config.
export YOLO_CONFIG_DIR="$PWD/.ultralytics"

mkdir -p data/calibration data/check out
if [ ! -d data/calibration/coco128 ]; then
    curl -L --fail -o data/coco128.zip https://github.com/ultralytics/assets/releases/download/v0.0.0/coco128.zip
    unzip -q -o data/coco128.zip 'coco128/images/*' -d data/calibration
    rm data/coco128.zip
fi
if [ ! -d data/check/val2017 ]; then
    curl -L --fail -o data/val2017.zip http://images.cocodataset.org/zips/val2017.zip
    unzip -q -o data/val2017.zip -d data/check
    rm data/val2017.zip
fi

if [ ! -f out/things_detect.onnx ]; then
    uv run --isolated --python 3.12 --with ultralytics --with onnx --with onnxslim \
        --with onnxruntime things_onnx.py --out out
fi

uv run --isolated --python 3.12 --with "rknn-toolkit2==2.3.2" --with pillow --with onnxruntime \
    --with "setuptools<81" --with "onnx==1.16.1" \
    things_rknn.py out/things_detect.onnx --calibration data/calibration --check data/check \
    --report out/check.json "$@"
ls -la out
