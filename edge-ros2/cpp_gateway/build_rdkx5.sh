#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT_BIN="${ROOT_DIR}/edge-ros2/cpp_gateway/rt_gateway_bench"

g++ -O2 -std=c++20 -Wall -Wextra -Werror \
    -I"${ROOT_DIR}/edge-ros2/cpp_gateway/include" \
    "${ROOT_DIR}/edge-ros2/cpp_gateway/src/rt_gateway_bench.cpp" \
    -o "${OUT_BIN}" -lm

echo "Built ${OUT_BIN}"
"${OUT_BIN}" --selftest
