package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Feeder: one DC motor between the intake and the flywheel.
 * feed() pushes a ball into the flywheel (fires); reverse() backs it out to clear a jam.
 *
 * Gate feed() on Flywheel.isAtSpeed() so every ball leaves at the same RPM.
 */
public class Feeder {
    public enum State { STOPPED, FEEDING, REVERSING }

    public static double FEED_POWER = -1.0;
    public static double REVERSE_POWER = 0.6;

    private final DcMotor motor;
    public State state = State.STOPPED;

    public Feeder(HardwareMap hwMap, String motorName) {
        motor = hwMap.get(DcMotor.class, motorName);
        // Flip to REVERSE if feed() pulls balls away from the flywheel.
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        stop();
    }

    public Feeder(HardwareMap hwMap) {
        this(hwMap, "feeder");
    }
    public void feed() {
        state = State.FEEDING;
    }

    public void reverse() {
        state = State.REVERSING;
    }

    public void stop() {
        state = State.STOPPED;
        motor.setPower(0);
    }

    /** Applies the power for the current state. Call once per loop. */
    public void update() {
        switch (state) {
            case FEEDING: motor.setPower(FEED_POWER); break;
            case REVERSING: motor.setPower(REVERSE_POWER); break;
            default: motor.setPower(0); break;
        }
    }
}
