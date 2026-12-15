package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.neuronpathing.HiveAimController;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronDrive;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronLocalizer;

/**
 * Aim Tuner: measures how THIS robot turns, then sets the aim controller's gains to match.
 *
 * Put the robot on the floor with about 3 feet of clear space around it (it spins in place,
 * less than one full turn). Press A to run, B to abort. It:
 *   1. slowly ramps turn power until the robot starts rotating -> breakaway power (KS) and
 *      which way a positive command actually turns (turn polarity);
 *   2. holds a steady turn power and measures the resulting turn speed -> K (rad/s per power);
 *   3. computes KP / KD from K and applies them live.
 * Values are applied to the running app immediately (so 9324 TeleOp / Auto use them until the
 * Robot Controller app restarts). Copy the printed values into HiveAimController (and polarity
 * into NeuronDrive.CCW_TO_MANUAL_TURN_SIGN) to make them permanent.
 */
@TeleOp(name = "Aim Tuner", group = "Tuning")
public class AimTuner extends LinearOpMode {
    static final double RAMP_STEP = 0.01, RAMP_STEP_S = 0.08, RAMP_MAX = 0.40;
    static final double MOVING_DEG_S = 15, STEADY_POWER = 0.50, STEADY_S = 1.0, MEASURE_FROM_S = 0.55;

    private enum Phase { IDLE, RAMP, COAST, STEADY, DONE, FAILED }

    @Override
    public void runOpMode() {
        NeuronLocalizer localizer = new NeuronLocalizer(hardwareMap, telemetry, FieldConstants.POD_X_OFFSET_MM, FieldConstants.POD_Y_OFFSET_MM);
        localizer.calibrate(false);
        NeuronDrive drive = new NeuronDrive(hardwareMap, localizer, FieldConstants.TRACK_WIDTH_IN);

        while (opModeInInit()) {
            telemetry.addLine("Clear ~3 ft around the robot. Press START, then A to run the test.");
            telemetry.addData("Pinpoint", localizer.getStatus());
            telemetry.update();
            idle();
        }

        Phase phase = Phase.IDLE;
        double phaseStart = 0, power = 0, lastStep = 0, breakaway = Double.NaN, polarity = 1;
        double sum = 0; int count = 0;
        double k = Double.NaN, kp = Double.NaN, kd = Double.NaN;
        String message = "";
        try {
            while (opModeIsActive()) {
                double now = getRuntime();
                drive.update();
                double yaw = localizer.getYawRateRad();
                boolean ok = localizer.isReady() && Double.isFinite(yaw);
                if (gamepad1.bWasPressed()) { phase = Phase.IDLE; message = "aborted"; }
                if (gamepad1.aWasPressed() && (phase == Phase.IDLE || phase == Phase.DONE || phase == Phase.FAILED)) {
                    phase = Phase.RAMP; phaseStart = lastStep = now; power = RAMP_STEP; breakaway = k = kp = kd = Double.NaN; message = "";
                }
                if (!ok && phase != Phase.IDLE && phase != Phase.DONE && phase != Phase.FAILED) {
                    phase = Phase.FAILED; message = "Pinpoint not ready";
                }

                switch (phase) {
                    case RAMP:
                        drive.aimDrive(0, 0, power, 0);
                        if (Math.abs(Math.toDegrees(yaw)) > MOVING_DEG_S) {
                            breakaway = power - RAMP_STEP;          // last power that did not move it
                            polarity = Math.signum(yaw);            // +1 if a positive command turned CCW
                            phase = Phase.COAST; phaseStart = now; drive.stop(); drive.manualMode();
                        } else if (now - lastStep >= RAMP_STEP_S) {
                            power += RAMP_STEP; lastStep = now;
                            if (power > RAMP_MAX) { phase = Phase.FAILED; message = "robot never rotated by " + RAMP_MAX + " power"; }
                        }
                        break;
                    case COAST:
                        drive.aimDrive(0, 0, 0, 0);
                        if (now - phaseStart > 0.6) { phase = Phase.STEADY; phaseStart = now; sum = 0; count = 0; }
                        break;
                    case STEADY:
                        // Commanded so that it turns physically CCW (polarity-corrected).
                        drive.aimDrive(0, 0, STEADY_POWER * polarity, 0);
                        if (now - phaseStart >= MEASURE_FROM_S) { sum += Math.abs(yaw); count++; }
                        if (now - phaseStart >= STEADY_S) {
                            double w = count > 0 ? sum / count : 0;
                            k = w / Math.max(0.05, STEADY_POWER - breakaway);
                            if (!(k > 0.3 && Double.isFinite(k))) { phase = Phase.FAILED; message = "turn speed too low to measure"; break; }
                            kp = Math.max(1.5, Math.min(4.0, 12.0 / k));
                            kd = Math.max(0.06, Math.min(0.35, 0.8 / k));
                            HiveAimController.polarity = polarity;
                            HiveAimController.KS = Math.min(0.2, Math.max(0.02, breakaway));
                            HiveAimController.KP = kp; HiveAimController.KD = kd;
                            phase = Phase.DONE; drive.manualMode(); drive.stop(); drive.manualMode();
                        }
                        break;
                    case IDLE: case DONE: case FAILED: default:
                        drive.aimDrive(0, 0, 0, 0);
                        break;
                }

                telemetry.addData("phase", phase);
                telemetry.addData("yaw rate deg/s", "%.0f", Math.toDegrees(yaw));
                if (phase == Phase.RAMP) telemetry.addData("ramp power", "%.2f", power);
                if (!message.isEmpty()) telemetry.addData("note", message);
                if (phase == Phase.IDLE) telemetry.addLine("A = run test, B = abort");
                if (phase == Phase.DONE) {
                    telemetry.addLine("DONE - applied live. Copy these into HiveAimController to keep them:");
                    telemetry.addData("polarity (turn direction)", "%+.0f%s", polarity,
                            polarity < 0 ? "   <- a +command turned the robot CW; also set NeuronDrive.CCW_TO_MANUAL_TURN_SIGN = -(current)" : "");
                    telemetry.addData("KS (breakaway)", "%.3f", HiveAimController.KS);
                    telemetry.addData("K (rad/s per power) / full-power spin", "%.2f / %.0f deg/s", k, Math.toDegrees(k));
                    telemetry.addData("KP", "%.2f", kp);
                    telemetry.addData("KD", "%.3f", kd);
                    telemetry.addLine("A = run again");
                }
                telemetry.update();
                idle();
            }
        } finally {
            drive.stop();
        }
    }
}
