package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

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
 * 9324 autonomous (BLUE). Auto_2 drives to the first point, holds there while shoot() fires
 * the balls, then splines through the rest of the route.
 */
@Autonomous(name = "9324 Auto")
public class Team9324Auto extends LinearOpMode {
    /** Longest shoot() waits for the flywheel to reach speed before feeding anyway. */
    public static double SPIN_UP_TIMEOUT_MS = 2000;
    /** How long the robot sits still feeding after it arrives -- long enough for 4 balls. Tune this. */
    public static double SHOOT_TIME_MS = 4000;
    /**
     * If the flywheel is below speed for this long while shooting, feed anyway. Without this a
     * flywheel that never quite reaches its target RPM (untuned kF, wrong direction, encoder
     * unplugged) would hold the feeder off forever and the robot would never shoot.
     */
    public static double FEED_ANYWAY_AFTER_MS = 800;

    NeuronLocalizer localizer;
    NeuronDrive drive;
    Flywheel flywheel;
    Feeder feeder;
    Intake intake;
    Alliance alliance = Alliance.BLUE;

    @Override
    public void runOpMode() throws InterruptedException {
        localizer = new NeuronLocalizer(hardwareMap, telemetry, FieldConstants.POD_X_OFFSET_MM, FieldConstants.POD_Y_OFFSET_MM);
        drive = new NeuronDrive(hardwareMap, localizer, FieldConstants.TRACK_WIDTH_IN);
        flywheel = new Flywheel(hardwareMap, telemetry);
        feeder = new Feeder(hardwareMap);
        intake = new Intake(hardwareMap);

        // Calibrate BEFORE assigning the field pose. Place the robot there before INIT.
        localizer.calibrate(true);
        localizer.setPosition(corner(83.5, 135, 90));
        while (opModeInInit()) {
            Pose2D pose = localizer.getPose();
            telemetry.addLine("BLUE route: start at corner (83.5, 135), heading 90 deg.");
            telemetry.addLine("Confirm physical placement with D-pad right. No automatic motion without confirmation.");
            if (gamepad1.dpadRightWasPressed() && localizer.isReady())
                NeuronLocalizer.confirmFieldReference(alliance);
            telemetry.addData("Ready / field confirmed", "%s / %b", localizer.getStatus(), NeuronLocalizer.hasFieldReference());
            telemetry.addData("pose", "%.1f %.1f %.1f", pose.x, pose.y, Math.toDegrees(pose.h));
            telemetry.update(); idle();
        }
        if (isStopRequested() || !localizer.isReady() || !NeuronLocalizer.hasFieldReference()) return;

        try {
            Auto_2();
        } finally {
            drive.stop(); flywheel.stop(); feeder.stop(); intake.stop();
        }
    }

    /**
     * Your route. The numbers are exactly the ones you wrote (0-144 corner frame, blue side);
     * corner() converts them into this project's field frame.
     */
    public void Auto_2() {
        localizer.setPosition(corner(83.5, 135, 90));
        flywheel.spinUp();                                    // spin up while we drive

        drive.goToPoint(corner(83.5, 124.5, 90), false, 1);
        driveToTarget();
        shoot();                                              // sit here and fire the balls
        if (!opModeIsActive()) return;

        drive.splineToPoint(corner(129, 79.5, 90), true, true, 1, 1);
        driveToTarget();
        drive.splineToPoint(corner(130, 49.5, 90), false, true, 1, 1);
        driveToTarget();
    }

    /** 0-144 corner frame (x, y, heading deg) -> center-origin field frame used by FieldConstants. */
    private static Pose2D corner(double x, double y, double headingDeg) {
        return new Pose2D(72 - x, 72 - y, MathFunc.angleWrap(Math.toRadians(headingDeg) + Math.PI));
    }

    /** False when the field reference is lost or the pose is impossible -- the auto must stop. */
    private boolean healthy() {
        return NeuronLocalizer.hasFieldReference()
                && !(localizer.isReady() && !FieldConstants.plausibleFieldPose(drive.pose));
    }

    /**
     * Fires from where the robot is standing. Waits (up to SPIN_UP_TIMEOUT_MS) for the flywheel
     * to reach speed, then feeds for SHOOT_TIME_MS, pausing the feeder whenever a shot pulls the
     * flywheel out of tolerance. The drive keeps holding its position the whole time, so the
     * robot does not move until shooting is done.
     */
    private void shoot() {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !flywheel.isAtSpeed() && timer.milliseconds() < SPIN_UP_TIMEOUT_MS) {
            telemetry.addLine("SHOOT: waiting for flywheel");
            updateAll(); idle();
            if (!healthy()) { requestOpModeStop(); return; }
        }
        timer.reset();
        ElapsedTime sinceAtSpeed = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < SHOOT_TIME_MS) {
            if (flywheel.isAtSpeed()) sinceAtSpeed.reset();
            boolean feed = flywheel.isAtSpeed() || sinceAtSpeed.milliseconds() > FEED_ANYWAY_AFTER_MS;
            if (feed) feeder.feed(); else feeder.stop();
            telemetry.addLine(feed ? "SHOOT: feeding" : "SHOOT: recovering");
            updateAll(); idle();
            if (!healthy()) { requestOpModeStop(); return; }
        }
        feeder.stop(); feeder.update();
    }

    // Blocks until the active goToPoint()/splineToPoint() move finishes. NeuronDrive
    // only moves while update() is being called, so every move needs one of these.
    private void driveToTarget() {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && drive.isBusy() && timer.milliseconds() < 8000) {
            updateAll(); idle();
            if (!healthy()) { drive.stop(); requestOpModeStop(); return; }
            if (!localizer.isReady()) break;   // update() already zeroed power; stop waiting
        }
        if (drive.isBusy()) drive.stop();
    }

    // One loop of everything: drive (follows the path or holds position), the flywheel's
    // PIDF, feeder and intake, and telemetry.
    private void updateAll() {
        drive.update();
        flywheel.update();
        feeder.update();
        intake.update();
        telemetry.addData("state", drive.driveState);
        telemetry.addData("x", drive.pose.x);
        telemetry.addData("y", drive.pose.y);
        telemetry.update();
    }
}
