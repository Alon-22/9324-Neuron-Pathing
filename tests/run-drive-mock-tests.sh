#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT
# Test-only facsimiles of the SDK API. Not an SDK build or robot hardware test.
find tests/sdk-stubs TeamCode/src/main/java -name '*.java' > "$OUT/sources"
echo tests/HiveDriveMockTest.java >> "$OUT/sources"
javac --release 8 -d "$OUT" @"$OUT/sources"
java -cp "$OUT" HiveDriveMockTest
