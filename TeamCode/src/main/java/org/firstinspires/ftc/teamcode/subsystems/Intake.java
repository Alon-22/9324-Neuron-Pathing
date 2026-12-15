package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Intake: one open-loop motor. The sign of IN_POWER / OUT_POWER sets which way is
 * "in" -- flip them (or the motor direction) if the intake spins backwards.
 */
public class Intake {
    public enum State { STOPPED, IN, OUT }

    public static double IN_POWER = 1.0;
    public static double OUT_POWER = -0.8;

    private final DcMotorEx motor;
    public State state = State.STOPPED;

    public Intake(HardwareMap hwMap, String motorName) {
        motor = hwMap.get(DcMotorEx.class, motorName);
        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        stop();
    }

    public Intake(HardwareMap hwMap) {
        this(hwMap, "intake");
    }

    public void spinIn() {
        state = State.IN;
    }

    public void spinOut() {
        state = State.OUT;
    }

    public void stop() {
        state = State.STOPPED;
        motor.setPower(0);
    }

    /** Applies the power for the current state. Call once per loop. */
    public void update() {
        switch (state) {
            case IN: motor.setPower(IN_POWER); break;
            case OUT: motor.setPower(OUT_POWER); break;
            default: motor.setPower(0); break;
        }
    }
}
