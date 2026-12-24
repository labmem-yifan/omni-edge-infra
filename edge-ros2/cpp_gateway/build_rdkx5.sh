#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BENCH_BIN="${ROOT_DIR}/edge-ros2/cpp_gateway/rt_gateway_bench"
DAEMON_BIN="${ROOT_DIR}/edge-ros2/cpp_gateway/rt_gateway_daemon"

g++ -O2 -std=c++20 -Wall -Wextra -Werror \
    -I"${ROOT_DIR}/edge-ros2/cpp_gateway/include" \
    "${ROOT_DIR}/edge-ros2/cpp_gateway/src/rt_gateway_bench.cpp" \
    -o "${BENCH_BIN}" -lm

g++ -O2 -std=c++20 -Wall -Wextra -Werror -pthread \
    -I"${ROOT_DIR}/edge-ros2/cpp_gateway/include" \
    "${ROOT_DIR}/edge-ros2/cpp_gateway/src/rt_gateway_daemon.cpp" \
    -o "${DAEMON_BIN}" -lpthread -lm

echo "Built ${BENCH_BIN} and ${DAEMON_BIN}"
"${BENCH_BIN}" --selftest
"${DAEMON_BIN}" --selftest
