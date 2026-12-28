#!/usr/bin/env bash
set -e
mkdir -p build outputs
echo "[AXM-BLENDER] Building native C++20 engine under -std=c++20 -O3 -fopenmp -Wall -Wextra..."
g++ -O3 -march=native -fopenmp -pthread -std=c++20 -Wall -Wextra -s native/main.cpp -ldl -o build/axm-blender-cli
echo "[AXM-BLENDER] Build complete: build/axm-blender-cli ($(du -h build/axm-blender-cli | cut -f1))"
