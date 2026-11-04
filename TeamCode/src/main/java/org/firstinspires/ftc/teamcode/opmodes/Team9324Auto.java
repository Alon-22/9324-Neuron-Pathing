package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.neuronpathing.NeuronDrive;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronLocalizer;
import org.firstinspires.ftc.teamcode.neuronpathing.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 * 9324 autonomous skeleton: shoot the preloads, intake while driving to pick up more,
 * come back and shoot again. The points below are placeholders -- plan the real path in
 * the Neuron Path Planner and paste its generated calls over them, keeping the
 * flywheel/intake/shoot() calls between the drive moves.
 *
 * The flywheel spins up while driving to the shooting spot so it's (nearly) at speed on
 * arrival; shoot() waits for it, then feeds.
 */
@Autonomous(name = "9324 Auto")
public class Team9324Auto extends LinearOpMode {
    /** Longest shoot() will wait for the flywheel, so a bad tune can't stall the whole auto. */
    public static double SPIN_UP_TIMEOUT_MS = 2000;
    /** How long to run the feeder per volley -- long enough to empty the robot. */
    public static double FEED_TIME_MS = 2500;

    NeuronLocalizer localizer;
    NeuronDrive drive;
    Flywheel flywheel;
    Feeder feeder;
    Intake intake;

    @Override
    public void runOpMode() throws InterruptedException {
        localizer = new NeuronLocalizer(hardwareMap, telemetry, /*xOffsetMm=*/38.5, /*yOffsetMm=*/1.6);
        drive = new NeuronDrive(hardwareMap, localizer, /*trackWidthIn=*/14);
        flywheel = new Flywheel(hardwareMap, telemetry);
        feeder = new Feeder(hardwareMap);
        intake = new Intake(hardwareMap);

        // Set this to wherever your robot actually starts on the field.
        localizer.setPosition(new Pose2D(0, 0, 0));
        localizer.calibrate(true);

        waitForStart();
        if (isStopRequested()) return;

        // TODO: replace these placeholder moves with the path from the Neuron Path Planner.
        localizer.setPosition(new Pose2D(64.5, -60.5, Math.toRadians(180 - -0)));
        drive.goToPoint(new Pose2D(45.5, -62, Math.toRadians(180 - 0)), false, 1);
        driveToTarget();

    }

    // Waits (up to SPIN_UP_TIMEOUT_MS) for the flywheel to reach speed, then feeds for
    // FEED_TIME_MS, pausing the feeder whenever a shot pulls the flywheel out of tolerance.
    private void shoot() {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !flywheel.isAtSpeed() && timer.milliseconds() < SPIN_UP_TIMEOUT_MS) {
            updateAll();
        }
        timer.reset();
        while (opModeIsActive() && timer.milliseconds() < FEED_TIME_MS) {
            if (flywheel.isAtSpeed()) feeder.feed(); else feeder.stop();
            updateAll();
        }
        feeder.stop();
    }

    // Blocks until the active goToPoint()/splineToPoint() move finishes. NeuronDrive
    // only moves while update() is being called, so every move needs one of these.
    private void driveToTarget() {
        while (opModeIsActive() && drive.isBusy()) {
            updateAll();
        }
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
