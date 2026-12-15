package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Flywheel;

/**
 * Flywheel PIDF tuner. Watch "flywheel target RPM" vs "flywheel actual RPM" on the
 * Driver Hub; change gains in Flywheel.java and redeploy between runs.
 *
 * Gamepad1: A starts/stops the flywheel. B toggles STEP_TEST, which flips the target
 * between TARGET_RPM and LOW_RPM every STEP_PERIOD_S seconds -- a repeatable step
 * response so you can see rise time, overshoot, and recovery.
 *
 * Tuning recipe: kP = kI = kD = 0, raise kF until actual settles just under target,
 * then raise kP until steps are fast without oscillating. Copy final values into
 * Flywheel.java.
 */
@TeleOp(name = "Flywheel Tuner", group = "Tuning")
public class FlywheelTuner extends LinearOpMode {
    public static double TARGET_RPM = 3000;
    public static double LOW_RPM = 2000;
    public static double STEP_PERIOD_S = 2.0;
    public static boolean STEP_TEST = false;

    @Override
    public void runOpMode() {
        Flywheel flywheel = new Flywheel(hardwareMap, telemetry);
        ElapsedTime stepTimer = new ElapsedTime();

        telemetry.addLine("A: start/stop flywheel   B: toggle step test");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) flywheel.toggle();
            if (gamepad1.bWasPressed()) {
                STEP_TEST = !STEP_TEST;
                stepTimer.reset();
            }

            boolean low = STEP_TEST && ((int) (stepTimer.seconds() / STEP_PERIOD_S)) % 2 == 1;
            flywheel.setTargetRPM(low ? LOW_RPM : TARGET_RPM);
            flywheel.update();

            telemetry.addData("step test", STEP_TEST);
            telemetry.update();
        }
    }
}
