package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.FieldConstants.Alliance;
import org.firstinspires.ftc.teamcode.neuronpathing.MathFunc;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronDrive;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronLocalizer;
import org.firstinspires.ftc.teamcode.neuronpathing.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 * 9324 TeleOp: field-centric drive with auto-aim at the HIVE, plus the flywheel, feeder and
 * intake. Button layout, aim and tap-to-feed come from the Red/Blue BIOBUZZ TeleOps; here they
 * use the Pinpoint's odometry instead of drive-wheel encoders, so the pose auto ends on
 * carries straight into TeleOp. Field positions are in FieldConstants.
 *
 * Hardware config names:
 *   frontLeft, frontRight, backLeft, backRight   drive motors
 *   pinpoint                                     goBILDA Pinpoint
 *   flywheel                                     flywheel motor (encoder cable plugged in)
 *   feeder                                       feeder CR servo
 *   intake                                       intake motor
 *
 * INIT: X = blue, B = red. Starts on whichever half of the field the robot is on (where auto
 * left it). If auto didn't run, put the robot on the reset spot and press Options.
 *
 * Gamepad1:
 *   left stick        drive, field-centric: up = away from your alliance wall
 *   right stick x     turn
 *   A (hold)          auto-aim: turn the shooter toward your HIVE (left stick still drives)
 *   B (tap)           feed for FEED_TIME_S while the flywheel is at speed. A tap while it
 *                     isn't at speed cancels a feed in progress.
 *   left trigger      intake in
 *   left bumper       intake out, feeder backwards (clears a jam)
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
    /** Auto-aim turn power per radian of heading error, capped at AIM_MAX_TURN. */
    public static double AIM_KP = 1.8;
    public static double AIM_MAX_TURN = 0.35;
    /** Within this many degrees of the HIVE counts as aimed: stop turning. */
    public static double AIM_DEADBAND_DEG = 2.0;

    @Override
    public void runOpMode() {
        NeuronLocalizer localizer = new NeuronLocalizer(hardwareMap, telemetry, /*xOffsetMm=*/38.5, /*yOffsetMm=*/1.6);
        // Keep whatever pose auto left in the Pinpoint; just recalibrate the IMU while still.
        // Without this, every getPose() adds a "before calibrate()" warning to the Driver Hub log.
        localizer.calibrate(false);
        NeuronDrive drive = new NeuronDrive(hardwareMap, localizer, /*trackWidthIn=*/14);
        Flywheel flywheel = new Flywheel(hardwareMap, telemetry);
        Feeder feeder = new Feeder(hardwareMap);
        Intake intake = new Intake(hardwareMap);

        Alliance alliance = FieldConstants.sideOf(localizer.getPose());

        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) alliance = Alliance.BLUE;
            if (gamepad1.bWasPressed()) alliance = Alliance.RED;
            if (gamepad1.optionsWasPressed()) localizer.setPosition(FieldConstants.resetPose(alliance));

            Pose2D pose = localizer.getPose();
            telemetry.addData("Alliance (X = blue, B = red)", alliance);
            telemetry.addLine("Options: reset odometry (robot on the corner tile, shooter against the wall)");
            telemetry.addData("pose", "x %.1f  y %.1f  h %.1f°", pose.x, pose.y, Math.toDegrees(pose.h));
            telemetry.update();
        }

        double feedUntil = 0;

        while (opModeIsActive()) {
            drive.update();
            Pose2D pose = drive.pose;

            if (gamepad1.optionsWasPressed()) localizer.setPosition(FieldConstants.resetPose(alliance));

            if (gamepad1.rightBumperWasPressed()) flywheel.toggle();
            if (gamepad1.xWasPressed()) flywheel.setTargetRPM(Flywheel.CLOSE_RPM);
            if (gamepad1.yWasPressed()) flywheel.setTargetRPM(Flywheel.FAR_RPM);
            if (gamepad1.dpadUpWasPressed()) flywheel.increaseSpeed();
            if (gamepad1.dpadDownWasPressed()) flywheel.decreaseSpeed();

            // Holding A replaces the right stick's turning with a P controller on the heading to the HIVE.
            double aimErrorDeg = Math.toDegrees(MathFunc.angleWrap(FieldConstants.headingToHive(pose, alliance) - pose.h));
            double turn = gamepad1.right_stick_x;
            if (gamepad1.a) {
                // Heading is counter-clockwise positive but + turn spins clockwise, hence the minus.
                turn = Math.abs(aimErrorDeg) <= AIM_DEADBAND_DEG ? 0
                        : Range.clip(-AIM_KP * Math.toRadians(aimErrorDeg), -AIM_MAX_TURN, AIM_MAX_TURN);
            }
            drive.fieldCentric(-gamepad1.left_stick_y, gamepad1.left_stick_x, turn,
                    pose.h - FieldConstants.driverForwardHeading(alliance));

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
            telemetry.addData("aim", gamepad1.a
                    ? (Math.abs(aimErrorDeg) <= AIM_DEADBAND_DEG ? "AIMED" : "turning") : "manual");
            telemetry.addData("aim error (deg)", "%.1f", aimErrorDeg);
            telemetry.addData("distance to hive (in)", "%.1f", FieldConstants.distanceToHive(pose, alliance));
            telemetry.addData("feeder", feeder.state);
            telemetry.addData("intake", intake.state);
            telemetry.addData("pose", "x %.1f  y %.1f  h %.1f°", pose.x, pose.y, Math.toDegrees(pose.h));
            telemetry.update();
        }
    }
}
