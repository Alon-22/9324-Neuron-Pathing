package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.neuronpathing.NeuronDrive;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronLocalizer;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 * 9324 TeleOp: robot-centric drive plus the flywheel, feeder and intake.
 *
 * Hardware config names:
 *   frontLeft, frontRight, backLeft, backRight   drive motors
 *   pinpoint                                     goBILDA Pinpoint
 *   flywheel                                     flywheel motor (encoder cable plugged in)
 *   feeder                                       feeder CR servo
 *   intake                                       intake motor
 *
 * Gamepad1:
 *   sticks            drive (robot-centric)
 *   left bumper       flywheel on/off
 *   X / Y             close / far preset RPM
 *   dpad up / down    nudge target RPM by Flywheel.RPM_STEP
 *   right bumper      hold to feed -- only runs while the flywheel is at speed
 *   right trigger     hold to intake
 *   left trigger      hold to clear a jam (intake out + feeder reverse)
 *
 * TODO: replace the xOffsetMm/yOffsetMm and track width placeholders with 9324's
 * actual values (see the Installation doc / Tuning guide).
 */
@TeleOp(name = "9324 TeleOp")
public class Team9324TeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        NeuronLocalizer localizer = new NeuronLocalizer(hardwareMap, telemetry, /*xOffsetMm=*/0, /*yOffsetMm=*/0);
        // Keep whatever pose auto left in the Pinpoint; just recalibrate the IMU while still.
        // Without this, every getPose() adds a "before calibrate()" warning to the Driver Hub log.
        localizer.calibrate(false);
        NeuronDrive drive = new NeuronDrive(hardwareMap, localizer, /*trackWidthIn=*/14);
        Flywheel flywheel = new Flywheel(hardwareMap, telemetry);
        Feeder feeder = new Feeder(hardwareMap);
        Intake intake = new Intake(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {
            drive.drive(gamepad1);
            drive.update();

            if (gamepad1.leftBumperWasPressed()) flywheel.toggle();
            if (gamepad1.xWasPressed()) flywheel.setTargetRPM(Flywheel.CLOSE_RPM);
            if (gamepad1.yWasPressed()) flywheel.setTargetRPM(Flywheel.FAR_RPM);
            if (gamepad1.dpadUpWasPressed()) flywheel.increaseSpeed();
            if (gamepad1.dpadDownWasPressed()) flywheel.decreaseSpeed();

            if (gamepad1.left_trigger > 0.3) {
                intake.spinOut();
                feeder.reverse();
            } else {
                if (gamepad1.right_trigger > 0.3) intake.spinIn(); else intake.stop();
                // Pauses between balls while the flywheel recovers, so every shot leaves at the same RPM.
                if (gamepad1.right_bumper && flywheel.isAtSpeed()) feeder.feed(); else feeder.stop();
            }

            flywheel.update();
            feeder.update();
            intake.update();

            telemetry.addData("feeder", feeder.state);
            telemetry.addData("intake", intake.state);
            telemetry.addData("x", drive.pose.x);
            telemetry.addData("y", drive.pose.y);
            telemetry.addData("heading (deg)", Math.toDegrees(drive.pose.h));
            telemetry.update();
        }
    }
}
