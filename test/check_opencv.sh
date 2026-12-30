#!/usr/bin/env bash
# Requires OpenCV core and imgproc only. No DDS, generated messages or GUI.
set -euo pipefail
cd "$(dirname "$0")/.."
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
flags=(-I/usr/include/opencv4 -lopencv_imgproc -lopencv_core)
if command -v pkg-config >/dev/null && pkg-config --exists opencv4; then
    read -r -a flags <<< "$(pkg-config --cflags --libs opencv4)"
fi
"${CXX:-c++}" -std=c++17 -Wall -Wextra apps/common/test_image_filters.cpp "${flags[@]}" -o "$work/filters"
"$work/filters"
echo "OpenCV checks passed"
