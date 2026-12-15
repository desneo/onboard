#!/usr/bin/env bash
# 手动打包入口：通过 CMake 组装 output/plane 独立运行目录。
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${1:-/tmp/onboard_build}"

cmake --build "${BUILD_DIR}" -j8

echo "运行: cd ${ROOT}/output/plane && ./plane"
echo "注意: 系统运行库 需按部署环境提供"
