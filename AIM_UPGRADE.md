# Auto-aim upgrade

## What was wrong
- P-only turn controller: under ~4 deg error its output was too small to move the wheels, so the
  robot stalled just outside tolerance and never locked.
- Wrong turn direction (from the drive sign flips) shut aim off permanently instead of correcting.
- One bad Pinpoint read wiped the "field reference", silently disabling aim until Options was pressed.
- Nothing accounted for the target bearing changing while the driver translates.

## What changed
- `HiveAimController`: PD with damping relative to the target's own motion + breakaway (KS) +
  a stalled-only integral that learns stiction, 0.9 max turn power, slew-limited rise / instant braking.
  Auto-learns turn polarity (flips sign when a sustained command rotates the robot the wrong way).
- `NeuronLocalizer`: a dropped read only pauses aim; the reference is lost after `REFERENCE_LOSS_S` (1 s) of bad reads.
- `Team9324Auto`: waits out brief dropouts instead of aborting.
- `Team9324TeleOp`: INIT shows "AIM READY / NOT READY: why", controller rumbles when aim locks, extra telemetry.
- New `Aim Tuner` OpMode (group "Tuning"): measures turn direction, breakaway and turn speed, sets KS/KP/KD/polarity live.

## To use
1. Run **Aim Tuner** once (3 ft clear space, press A). Copy the printed values into `HiveAimController`.
2. In 9324 TeleOp INIT: X/B alliance, then Options on the start corner. INIT should say "AIM READY".
3. Hold ✕ (cross, the bottom button). Rumble = locked.
Still needs on-robot verification: real Android build, Hive coordinates (`FieldConstants`), shooter offset.
