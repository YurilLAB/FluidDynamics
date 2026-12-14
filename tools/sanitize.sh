#!/usr/bin/env bash
# Builds and runs the test suite under AddressSanitizer + UndefinedBehaviorSanitizer without
# CMake (handy on machines that only have a compiler). Usage:
#   tools/sanitize.sh [g++|clang++] [build-dir]
set -euo pipefail
CXX="${1:-g++}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${2:-/tmp/fd-sanitize-$(basename "$CXX")}"
mkdir -p "$OUT"
FLAGS=(-std=c++20 -O1 -g -fno-omit-frame-pointer -fsanitize=address,undefined -fno-sanitize-recover=all
       -Wall -Wextra -Wpedantic -Wshadow -Wold-style-cast -Wdouble-promotion -Werror
       -I"$ROOT/include" -I"$ROOT/tests")
echo "compiler: $($CXX --version | head -1)"
objs=()
for src in "$ROOT"/src/*/*.cpp "$ROOT"/tests/*.cpp; do
  obj="$OUT/$(basename "$(dirname "$src")")_$(basename "$src" .cpp).o"
  "$CXX" "${FLAGS[@]}" -c "$src" -o "$obj" &
  objs+=("$obj")
  while [ "$(jobs -rp | wc -l)" -ge 8 ]; do wait -n; done
done
wait
"$CXX" -fsanitize=address,undefined -pthread "${objs[@]}" -o "$OUT/fd_tests"
# The benchmark and example are not run here, but must compile warning-free with this compiler too.
"$CXX" "${FLAGS[@]}" -fsyntax-only "$ROOT/bench/fd_bench.cpp" "$ROOT/examples/minimal_character.cpp"
ASAN_OPTIONS=detect_leaks=1:abort_on_error=1 UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 "$OUT/fd_tests"
