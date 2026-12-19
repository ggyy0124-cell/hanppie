#!/usr/bin/env bash
# Run the C++ SDK checks that CI runs on Linux and macOS, from the repository root.
#
#   scripts/check-cpp.sh [all|build|single-header|classroom|golden]
#
# Windows is checked by CMake/ctest and the Dev-C++ job in CI, not by this script.
# Set CMAKE and CTEST to use tools that are not on PATH (for example "uvx --from cmake cmake").
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"
CMAKE=${CMAKE:-cmake}
CTEST=${CTEST:-ctest}
PYTHON=${PYTHON:-python3}
AUDIO=shared/src/commonMain/composeResources/files/presets/friday_disco/audio/0_friday_night.opus

step() { printf '\n==> %s\n' "$*"; }

build() {
  step "Build the SDK and run its tests"
  $CMAKE -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
  $CMAKE --build cpp/build --config Release
  $CTEST --test-dir cpp/build -C Release --output-on-failure
}

single_header() {
  step "Compile and run the single header with the exam options"
  $PYTHON cpp/tools/amalgamate.py cpp/build/single/hanppie.h
  g++ -O2 -std=c++11 -DONLINE_JUDGE -Wall -Wextra -Icpp/build/single \
    cpp/tests/single_header.cpp -o cpp/build/single/check
  cpp/build/single/check
}

classroom() {
  step "Check the classroom samples match their C++ sources"
  if head -c 64 "$AUDIO" | grep -q 'git-lfs'; then
    echo "error: $AUDIO is a Git LFS pointer; run: git lfs pull --include=\"$AUDIO\"" >&2
    return 1
  fi
  $PYTHON cpp/tools/generate_classroom_samples.py --check
  step "Test the classroom runner"
  $PYTHON -m unittest discover -s cpp/classroom
  step "Compile every embedded classroom sample"
  $PYTHON cpp/tools/amalgamate.py cpp/build/classroom/hanppie.h
  $PYTHON cpp/tools/check_classroom_samples.py --header cpp/build/classroom/hanppie.h
}

golden() {
  step "Check the C++ golden vectors match the Python reference"
  uv run python cpp/tests/generate_golden.py | diff - cpp/tests/golden_vectors.inc
}

case "${1:-all}" in
  all) build; single_header; classroom; golden ;;
  build) build ;;
  single-header) single_header ;;
  classroom) classroom ;;
  golden) golden ;;
  *) echo "usage: $0 [all|build|single-header|classroom|golden]" >&2; exit 2 ;;
esac
step "OK"
