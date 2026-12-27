#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"

echo "==> Configuring CMake for Xtron Pro (STM32F412)..."
cmake -S xtron -B build/xtron -G Ninja -DCMAKE_TOOLCHAIN_FILE="$PWD/xtron/toolchain-arm.cmake"

echo "==> Building firmware & UF2..."
cmake --build build/xtron

mkdir -p release
cp build/xtron/flash_info_xtron.uf2 release/flash_info_xtron.uf2

echo ""
echo "Done! Drag and drop release/flash_info_xtron.uf2 onto your Xtron Pro USB drive."
