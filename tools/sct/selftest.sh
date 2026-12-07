#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT
javac --release 17 -d "$OUT" src/main/java/frc/robot/sharks/sct/core/SctMath.java src/main/java/frc/robot/sharks/sct/compact/CompactMath.java src/main/java/frc/robot/sharks/subsystems/swerve/control/DriveFeedforwardUtil.java tools/sct/SctSelfTest.java
java -cp "$OUT" SctSelfTest
javac --release 17 -d "$OUT" src/main/java/frc/robot/sharks/subsystems/swerve/control/DriveFaultPolicy.java src/main/java/frc/robot/sharks/subsystems/swerve/control/DriveSafety.java tools/sct/DriveFaultPolicySelfTest.java
java -cp "$OUT" DriveFaultPolicySelfTest
javac --release 17 -d "$OUT" src/main/java/frc/robot/sharks/subsystems/vision/VisionFusionPolicy.java tools/sct/VisionFusionPolicySelfTest.java
java -cp "$OUT" VisionFusionPolicySelfTest
