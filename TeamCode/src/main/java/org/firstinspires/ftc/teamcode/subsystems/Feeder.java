package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Feeder: one continuous-rotation servo between the intake and the flywheel.
 * feed() pushes a ball into the flywheel (fires); reverse() backs it out to clear a jam.
 *
 * Gate feed() on Flywheel.isAtSpeed() so every ball leaves at the same RPM.
 */
public class Feeder {
    public enum State { STOPPED, FEEDING, REVERSING }

    public static double FEED_POWER = -1.0;
    public static double REVERSE_POWER = 0.6;

    private final CRServo servo;
    public State state = State.STOPPED;

    public Feeder(HardwareMap hwMap, String servoName) {
        servo = hwMap.get(CRServo.class, servoName);
        // Flip to REVERSE if feed() pulls balls away from the flywheel.
        servo.setDirection(DcMotorSimple.Direction.FORWARD);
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
        servo.setPower(0);
    }

    /** Applies the power for the current state. Call once per loop. */
    public void update() {
        switch (state) {
            case FEEDING: servo.setPower(FEED_POWER); break;
            case REVERSING: servo.setPower(REVERSE_POWER); break;
            default: servo.setPower(0); break;
        }
    }
}
