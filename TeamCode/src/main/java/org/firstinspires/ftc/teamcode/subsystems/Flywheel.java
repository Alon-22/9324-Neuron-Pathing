package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.neuronpathing.PID;

/**
 * Flywheel shooter: one motor with an encoder, held at a target RPM by a PIDF velocity
 * controller. Follows the same subsystem pattern as ExampleClaw -- see docs/subsystems.md.
 *
 * Control law (run every loop in update()):
 *   power = kF * targetRPM  +  PID(targetRPM - currentRPM)
 * kF does most of the work (it's roughly 1 / free-speed RPM), the PID just cleans up
 * the remaining error and recovers speed after each shot.
 *
 * Tuning order (use FlywheelTuner): set kP/kI/kD to 0, raise kF until the flywheel settles
 * just under the target, then add kP until it recovers quickly after a shot without
 * oscillating. Only add kI if it still sits consistently below target.
 *
 * Usage:
 *   spinUp() / stop() / toggle()      -- turn the flywheel on/off
 *   setTargetRPM(rpm)                 -- set an exact speed
 *   increaseSpeed() / decreaseSpeed() -- nudge target by RPM_STEP
 *   isAtSpeed()                       -- true once within AT_SPEED_TOLERANCE_RPM
 *   update()                          -- call every loop; also adds telemetry lines
 */
public class Flywheel {
    public enum State { IDLE, SPINNING }

    // Encoder ticks per motor-shaft revolution. 28 is correct for goBILDA Yellow Jacket
    // 1:1 (6000 RPM) and REV HD Hex bare motors -- change it if yours is geared.
    public static double TICKS_PER_REV = 28;
    // Flywheel revolutions per motor revolution (e.g. 2.0 if the flywheel is geared up 2:1).
    public static double GEAR_RATIO = 1.0;

    public static double MAX_RPM = 6000;

    // Preset speeds (flywheel RPM) -- tune these on the field.
    public static double CLOSE_RPM = 3000;
    public static double FAR_RPM = 4200;
    public static double RPM_STEP = 100;
    public static double AT_SPEED_TOLERANCE_RPM = 75;

    // PIDF gains -- tune with FlywheelTuner.
    public static double kP = 0.0005;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 1.0 / 6000;

    private final DcMotorEx motor;
    private final Telemetry telemetry;
    private final PID pid = new PID(kP, kI, kD);

    public State state = State.IDLE;
    private double targetRPM = CLOSE_RPM;
    private double currentRPM = 0;
    private double power = 0;

    public Flywheel(HardwareMap hwMap, Telemetry telemetry, String motorName) {
        this.telemetry = telemetry;
        motor = hwMap.get(DcMotorEx.class, motorName);
        motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        // We do our own velocity control, so the built-in RUN_USING_ENCODER loop stays off.
        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        // Let the flywheel coast down instead of slamming the gearbox to a stop.
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        // Flip to REVERSE if the flywheel spins the wrong way or RPM reads negative.
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        stop();
    }

    public Flywheel(HardwareMap hwMap, Telemetry telemetry) {
        this(hwMap, telemetry, "flywheel");
    }

    public void spinUp() {
        pid.resetIntegral();
        state = State.SPINNING;
    }

    public void stop() {
        state = State.IDLE;
        power = 0;
        pid.resetIntegral();
        motor.setPower(0);
    }

    public void toggle() {
        if (state == State.SPINNING) stop(); else spinUp();
    }

    /** Sets the target speed. Takes effect immediately if already spinning. */
    public void setTargetRPM(double rpm) {
        targetRPM = Math.max(0, Math.min(MAX_RPM, rpm));
    }

    public void increaseSpeed() {
        setTargetRPM(targetRPM + RPM_STEP);
    }

    public void decreaseSpeed() {
        setTargetRPM(targetRPM - RPM_STEP);
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getCurrentRPM() {
        return currentRPM;
    }

    /** True when spinning and within AT_SPEED_TOLERANCE_RPM of the target -- gate feeding on this. */
    public boolean isAtSpeed() {
        return state == State.SPINNING && Math.abs(targetRPM - currentRPM) <= AT_SPEED_TOLERANCE_RPM;
    }

    /** Runs the PIDF loop and reports telemetry. Call once per loop; the OpMode calls telemetry.update(). */
    public void update() {
        // getVelocity() is ticks/sec at the motor shaft.
        currentRPM = motor.getVelocity() / TICKS_PER_REV * 60.0 * GEAR_RATIO;

        if (state == State.SPINNING) {
            pid.updatePID(kP, kI, kD);
            double output = kF * targetRPM + pid.update(targetRPM - currentRPM);
            // Never drive the flywheel backwards to slow it down -- just cut power and let it coast.
            power = Math.max(0, Math.min(1, output));
            motor.setPower(power);
        }

        telemetry.addData("flywheel state", state);
        telemetry.addData("flywheel target RPM", targetRPM);
        telemetry.addData("flywheel actual RPM", currentRPM);
        telemetry.addData("flywheel error RPM", targetRPM - currentRPM);
        telemetry.addData("flywheel power", power);
        telemetry.addData("flywheel at speed", isAtSpeed());
    }
}
