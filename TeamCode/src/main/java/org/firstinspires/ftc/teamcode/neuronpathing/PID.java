package org.firstinspires.ftc.teamcode.neuronpathing;

/**
 * A basic PID controller used by NeuronDrive to hold/approach a target point
 * once the robot is off the spline (DriveState.PID / CLOSEPID / HOLD_POS).
 */
public class PID {
    public double p;
    public double i;
    public double d;

    public PID(double p, double i, double d) {
        this.p = p;
        this.i = i;
        this.d = d;
    }

    double integral = 0;
    long lastLoopTime = System.nanoTime();
    double lastError = 0;
    double loopTime = 0.0;
    int counter = 0;

    public void resetIntegral() {
        integral = 0;
    }

    public void reset() {
        integral = lastError = loopTime = 0;
        counter = 0;
        lastLoopTime = System.nanoTime();
    }

    public double update(double error) { return calculate(error, Double.NaN, false); }

    /** Heading error in degrees; derivative on measured yaw avoids wrap and setpoint spikes. */
    public double updateHeading(double error, double yawRateDegPerSecond) {
        if (!Double.isFinite(yawRateDegPerSecond)) { reset(); return 0; }
        return calculate(error, -yawRateDegPerSecond, true);
    }

    private double calculate(double error, double measuredDerivative, boolean useMeasurement) {
        if (!Double.isFinite(error)) { reset(); return 0; }
        long now = System.nanoTime();
        double dt = (now - lastLoopTime) * 1e-9;
        boolean fresh = counter == 0 || dt < 0.001 || dt > 0.25;
        loopTime = fresh ? 0.01 : dt;
        if (fresh || Math.signum(lastError) != Math.signum(error)) resetIntegral();
        if (i != 0) {
            integral += error * loopTime;
            double cap = 1 / Math.abs(i);
            integral = Math.max(-cap, Math.min(cap, integral));
        } else integral = 0;
        double derivative = useMeasurement ? measuredDerivative : fresh ? 0 : (error - lastError) / loopTime;
        lastError = error;
        lastLoopTime = now;
        counter = 1;
        double result = p * error + i * integral + d * derivative;
        return Double.isFinite(result) ? result : 0;
    }

    public void updatePID(double p, double i, double d) {
        this.p = p;
        this.i = i;
        this.d = d;
    }
}
