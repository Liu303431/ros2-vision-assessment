#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source training_ws/install/local_setup.bash
training=training_ws/src/training_vision/training
g++ -O3 -march=native -I/usr/include/eigen3 -fPIC -shared "$training/gemm.cpp" -o outputs/gemm.so
python3 "$training/collect.py" | tee outputs/collect.log
python3 "$training/train.py" | tee outputs/training.log
python3 "$training/evaluate.py" | tee outputs/evaluate.log
(cd training_ws && colcon build --packages-select training_vision)
