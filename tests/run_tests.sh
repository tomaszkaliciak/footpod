#!/bin/sh
set -e

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
BIN="$REPO_DIR/build_replay/replay_footpod"
FIXTURES="$REPO_DIR/tests/fixtures"

fail=0

check() {
    local file="$1"
    local expected_steps="$2"

    out=$("$BIN" "$file")
    steps=$(echo "$out" | sed -n 's/.*steps=\([0-9]*\).*/\1/p')

    if [ "$steps" != "$expected_steps" ]; then
        echo "FAIL: $file expected steps=$expected_steps, got steps=$steps ($out)"
        fail=1
    else
        echo "PASS: $file -> $out"
    fi
}

check "$FIXTURES/stationary.csv" 0
check "$FIXTURES/three_steps.csv" 3

if [ "$fail" -eq 0 ]; then
    echo "All tests passed."
    exit 0
else
    echo "Some tests failed."
    exit 1
fi
