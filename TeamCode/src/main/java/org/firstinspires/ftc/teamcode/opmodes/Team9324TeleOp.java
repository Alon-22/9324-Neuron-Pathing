package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.FieldConstants.Alliance;
import org.firstinspires.ftc.teamcode.neuronpathing.HiveAimController;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronDrive;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronLocalizer;
import org.firstinspires.ftc.teamcode.neuronpathing.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 * 9324 TeleOp: robot-centric drive by default (with optional field-centric mode),
 * auto-aim at the HIVE, plus the flywheel, feeder and
 * intake. Button layout, aim and tap-to-feed come from the Red/Blue BIOBUZZ TeleOps; here they
 * use the Pinpoint's odometry instead of drive-wheel encoders, so the pose auto ends on
 * carries straight into TeleOp. Field positions are in FieldConstants.
 *
 * Hardware config names:
 *   frontLeft, frontRight, backLeft, backRight   drive motors
 *   pinpoint                                     goBILDA Pinpoint
 *   flywheel                                     flywheel motor (encoder cable plugged in)
 *   feeder                                       feeder DC motor
 *   intake                                       intake motor
 *
 * INIT: X = blue, B = red. A confirmed Auto field reference can be reused. Otherwise,
 * place the robot on the known reset spot and press Options; or confirm a measured
 * retained pose using D-pad right. Aiming is blocked without a field reference.
 *
 * Gamepad1:
 *   left stick        drive, field-centric: up = away from your alliance wall
 *   right stick x     turn
 *   ✕ / cross (hold)  auto-aim: turn the shooter toward your HIVE (left stick still drives)
 *                     (bottom face button; same physical button as A on an Xbox-style pad)
 *   B (tap)           feed for FEED_TIME_S while the flywheel is at speed. A tap while it
 *                     isn't at speed cancels a feed in progress.
 *   left trigger      intake in
 *   left bumper       intake out, feeder backwards (clears a jam)
 *   dpad left         toggle robot-centric / field-centric driving
 *   dpad up / down    flywheel target RPM +/- Flywheel.RPM_STEP
 *   right bumper      flywheel on/off
 *   X / Y             close / far preset RPM
 *   Options           reset odometry: robot centered on your alliance's corner tile (blue: audience
 *                     end of the blue wall, red: far end of the red wall), shooter end against the wall
 */
@TeleOp(name = "9324 TeleOp")
public class Team9324TeleOp extends LinearOpMode {
    /** How long one tap of B runs the feeder. */
    public static double FEED_TIME_S = 3.0;
    @Override
    public void runOpMode() {
        NeuronLocalizer localizer = new NeuronLocalizer(hardwareMap, telemetry, FieldConstants.POD_X_OFFSET_MM, FieldConstants.POD_Y_OFFSET_MM);
        // Keep whatever pose auto left in the Pinpoint; just recalibrate the IMU while still.
        // Calibrate while stationary; invalid samples disable field-centric and aiming.
        localizer.calibrate(false);
        NeuronDrive drive = new NeuronDrive(hardwareMap, localizer, FieldConstants.TRACK_WIDTH_IN);
        Flywheel flywheel = new Flywheel(hardwareMap, telemetry);
        Feeder feeder = new Feeder(hardwareMap);
        Intake intake = new Intake(hardwareMap);

        HiveAimController aim = new HiveAimController();
        Alliance alliance = NeuronLocalizer.referenceAlliance();
        // No automatic alliance guess from odometry. Explicit selection or known Auto handoff.
        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) alliance = Alliance.BLUE;
            if (gamepad1.bWasPressed()) alliance = Alliance.RED;
            if (gamepad1.optionsWasPressed() && alliance != null) {
                localizer.setPosition(FieldConstants.resetPose(alliance));
                if (localizer.isReady()) NeuronLocalizer.confirmFieldReference(alliance);
            }
            Pose2D pose = localizer.getPose();
            if (gamepad1.dpadRightWasPressed() && alliance != null && localizer.isReady())
                NeuronLocalizer.confirmFieldReference(alliance);
            telemetry.addData("AIM", aimReadiness(alliance, localizer));
            telemetry.addData("Alliance (X = blue, B = red)", alliance);
            telemetry.addLine("Options: reset on known corner; D-pad right: confirm measured retained pose");
            telemetry.addData("Field reference confirmed", NeuronLocalizer.hasFieldReference());
            telemetry.addData("Pinpoint", localizer.getStatus());
            telemetry.addData("pose", "x %.1f  y %.1f  h %.1f°", pose.x, pose.y, Math.toDegrees(pose.h));
            telemetry.update();
            idle();
        }

        double feedUntil = 0;
        boolean wasLocked = false;
        // Robot-centric is the predictable default while verifying motor directions.
        // Field-centric depends on a correctly calibrated Pinpoint and alliance.
        boolean fieldCentricEnabled = false;

        try {
            while (opModeIsActive()) {
                if (gamepad1.optionsWasPressed() && alliance != null) {
                    localizer.setPosition(FieldConstants.resetPose(alliance));
                    if (localizer.isReady()) NeuronLocalizer.confirmFieldReference(alliance);
                    aim.reset();
                }
                drive.update();
                Pose2D pose = drive.pose;
                boolean poseValid = localizer.isReady() && NeuronLocalizer.hasFieldReference()
                        && FieldConstants.plausibleFieldPose(pose);
                if (gamepad1.dpadLeftWasPressed()) fieldCentricEnabled = !fieldCentricEnabled;

                if (gamepad1.rightBumperWasPressed()) flywheel.toggle();
                if (gamepad1.xWasPressed()) flywheel.setTargetRPM(Flywheel.CLOSE_RPM);
                if (gamepad1.yWasPressed()) flywheel.setTargetRPM(Flywheel.FAR_RPM);
                if (gamepad1.dpadUpWasPressed()) flywheel.increaseSpeed();
                if (gamepad1.dpadDownWasPressed()) flywheel.decreaseSpeed();

                double manualTurn = gamepad1.right_stick_x;
                double ccw = aim.update(gamepad1.cross, poseValid, pose, alliance,
                        localizer.getYawRateRad(), manualTurn, getRuntime());
                // Short rumble the moment aim locks, so the driver knows when to shoot.
                if (aim.isLocked() && !wasLocked) gamepad1.rumble(150);
                wasLocked = aim.isLocked();
                boolean useField = fieldCentricEnabled && poseValid && alliance != null;
                double relativeHeading = useField ? pose.h - FieldConstants.driverForwardHeading(alliance) : 0;
                if (aim.controlsTurn()) {
                    drive.aimDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, ccw, relativeHeading);
                } else {
                    // Invalid pose/target never sends automatic rotation; manual remains available.
                    drive.fieldCentric(-gamepad1.left_stick_y, gamepad1.left_stick_x, manualTurn, relativeHeading);
                }

                if (gamepad1.bWasPressed()) {
                    feedUntil = flywheel.isAtSpeed() ? getRuntime() + FEED_TIME_S : 0;
                }
                if (gamepad1.left_bumper) {
                    intake.spinOut();
                    feeder.reverse();
                    feedUntil = 0;
                } else {
                    if (gamepad1.left_trigger > 0.3) intake.spinIn(); else intake.stop();
                    // Pauses between balls while the flywheel recovers, so every shot leaves at the same RPM.
                    if (getRuntime() < feedUntil && flywheel.isAtSpeed()) feeder.feed(); else feeder.stop();
                }

                flywheel.update();
                feeder.update();
                intake.update();

                telemetry.addData("alliance", alliance);
                telemetry.addData("drive mode (dpad left)", useField ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
                telemetry.addData("aim enabled (✕ / cross)", gamepad1.cross);
                telemetry.addData("aim state / locked", "%s / %b", aim.state, aim.isLocked());
                telemetry.addData("desired Hive heading deg", "%.2f", Math.toDegrees(aim.desired));
                telemetry.addData("aim error deg", "%.2f", Math.toDegrees(aim.error));
                telemetry.addData("distance to hive (in)", "%.1f", aim.distance);
                Pose2D hive = FieldConstants.hive(alliance);
                telemetry.addData("target (estimated; no camera)", hive == null ? "UNSELECTED" : String.format("%.1f, %.1f", hive.x, hive.y));
                telemetry.addData("localization / field reference", "%s / %b", localizer.getStatus(), poseValid);
                telemetry.addData("yaw rate deg/s", Math.toDegrees(localizer.getYawRateRad()));
                telemetry.addData("AIM", aimReadiness(alliance, localizer));
                telemetry.addData("P / D / KS / I -> output", "%.2f / %.2f / %.2f / %.2f -> %.2f",
                        aim.pOutput, aim.dOutput, aim.ksOutput, aim.iOutput, aim.output);
                telemetry.addData("target bearing rate deg/s", "%.1f", Math.toDegrees(aim.targetRate));
                telemetry.addData("turn polarity (auto-learned) / flips", "%+.0f / %d",
                        HiveAimController.polarity, HiveAimController.learnedFlips);
                telemetry.addData("mixed turn (driver sign)", drive.lastTurnCommand);
                telemetry.addData("feeder", feeder.state);
                telemetry.addData("intake", intake.state);
                telemetry.addData("pose", "x %.1f  y %.1f  h %.1f°", pose.x, pose.y, Math.toDegrees(pose.h));
                telemetry.update();
                idle();
            }
        } finally {
            drive.stop(); flywheel.stop(); feeder.stop(); intake.stop();
        }
    }

    /** One-line answer to "will holding ✕ aim right now, and if not, why not". */
    private static String aimReadiness(Alliance alliance, NeuronLocalizer localizer) {
        if (alliance == null) return "NOT READY: pick alliance (X = blue, B = red)";
        if (!localizer.isReady()) return "NOT READY: Pinpoint " + localizer.getStatus();
        if (!NeuronLocalizer.hasFieldReference()) return "NOT READY: press Options on the start corner (or D-pad right to confirm a measured pose)";
        return "READY - hold ✕ (cross)";
    }
}
