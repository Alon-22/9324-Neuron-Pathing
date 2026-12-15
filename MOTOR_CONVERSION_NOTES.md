# Motor conversion notes

All servo devices used by the custom `TeamCode` module have been converted to
`DcMotor` devices. Bundled FIRST SDK sample OpModes in `FtcRobotController` are
left untouched; they are examples rather than your team's robot code.

## Hardware configuration

- Configure the device named `feeder` as a **DC motor** (not a CR servo).
- Configure the device named `claw` as a **DC motor with an encoder** (not a positional servo).
- Other custom hardware names and controls are unchanged.

## Feeder

`Feeder` uses `RUN_WITHOUT_ENCODER` and retains its previous power values:
`FEED_POWER = -1.0`, `REVERSE_POWER = 0.6`. Verify the motor's rotation before
feeding game pieces; adjust its direction or the power signs if needed.

## ExampleClaw

`ExampleClaw` uses `RUN_TO_POSITION` with encoder targets. It assumes the claw
is physically **closed at INIT**, when the encoder is reset to zero. Its example
open target (`OPEN_TICKS = 450`) and movement power (`MOVE_POWER = 0.4`) are
starting values only. Tune them to the actual motor and gearing before running
the example OpModes. Never run the mechanism into a hard stop.

The claw motor's direction and a safe mechanical travel range must be verified
on the real robot; encoder ticks are not interchangeable with servo positions.

## Drive direction correction

`NeuronDrive` now sets both left drive motors to `FORWARD` and both right drive
motors to `REVERSE`, the opposite of the original code, to address reports that
forward input moved the robot backward. The final drive power output is now
additionally multiplied by `DRIVE_POWER_SIGN = -1.0` at the point where all four
motor powers are sent. This reverses **every drive motor's power** from the
previous ZIP, including manual forward, strafe, turn, and autonomous commands.
To restore the prior power signs, change `DRIVE_POWER_SIGN` to `1.0`.
These changes also affect autonomous paths.
Test the drivetrain slowly, with room around the robot, before attempting auto.
If forward drive is still backward, verify motor-name assignments and which
end is physically the front of the robot; motor direction cannot be confirmed
from software alone.

The basic robot-centric drive also no longer uses `right_stick_y` as extra
forward power. The left stick controls forward/strafe and `right_stick_x` turns.

`9324 TeleOp` now starts in **robot-centric** mode, so stick directions are
relative to the robot's physical front. Press **dpad left** during TeleOp to
toggle field-centric driving; telemetry shows the active mode. Choose the
correct alliance with X (blue) or B (red) during INIT before field-centric use.
If the alliance or Pinpoint heading is wrong, field-centric driving may feel
rotated or reversed. Use `Neuron TeleOp (Basic)` to isolate drive wiring.
