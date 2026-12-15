#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
J=TeamCode/src/main/java/org/firstinspires/ftc/teamcode
OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT
javac --release 8 -d "$OUT" "$J/FieldConstants.java" "$J/neuronpathing/MathFunc.java" "$J/neuronpathing/Pose2D.java" "$J/neuronpathing/HiveAimController.java" tests/HiveAimTest.java
java -cp "$OUT" HiveAimTest
