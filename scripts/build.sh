#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

BUILD_JOBS="$(getconf _NPROCESSORS_ONLN 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 4)"

echo "Configuring Pico firmware build..."
cmake -S "$ROOT_DIR" -B "$ROOT_DIR/build" -G Ninja -DPICO_SDK_FETCH_FROM_GIT=ON

echo "Building firmware (jobs: $BUILD_JOBS)..."
cmake --build "$ROOT_DIR/build" -j"$BUILD_JOBS"

echo "Build complete. UF2 files are in $ROOT_DIR/build"
