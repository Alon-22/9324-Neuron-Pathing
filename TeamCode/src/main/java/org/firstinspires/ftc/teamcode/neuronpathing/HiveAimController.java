package org.firstinspires.ftc.teamcode.neuronpathing;

import org.firstinspires.ftc.teamcode.FieldConstants;
import org.firstinspires.ftc.teamcode.FieldConstants.Alliance;

/**
 * Pure Java Hive heading controller. All angles / rates are radians; the returned command is
 * "physical CCW positive" and is already multiplied by the learned {@link #polarity}.
 *
 * Control law (per loop):
 *   u = KP*error                      proportional
 *     + KD*(targetRate - yawRate)     damping relative to the target's own motion
 *     + KS*sign(error)*ramp           static-friction breakaway (soft-ramped, so no chatter)
 *     + I                             stiction learner: only integrates while the robot is stalled
 *
 *  - targetRate is the (filtered) rate the Hive bearing is changing, so while the driver
 *    translates the robot keeps tracking instead of lagging behind.
 *  - Once locked, only the PD part runs (no breakaway/integral) with a small dead-band.
 *  - Turn polarity is learned: if a sustained command turns the robot the wrong way, the sign is
 *    flipped and aiming continues. The learned sign is static, so it survives across OpModes
 *    until the robot-controller app restarts. See NeuronDrive.CCW_TO_MANUAL_TURN_SIGN to make it
 *    permanent.
 */
public final class HiveAimController {
    // ---- gains (run "Aim Tuner" to measure these on the real robot) ----
    public static double KP = 2.5, KD = 0.15, MAX_TURN = 0.9;
    /** Breakaway power; soft-ramped in over KS_RAMP_DEG so it fades out as the error closes. */
    public static double KS = 0.07, KS_RAMP_DEG = 3.0;
    /** Stiction learner: integral gain, authority limit, and "stalled" yaw-rate threshold. */
    public static double KI = 3.0, I_MAX = 0.18, STALL_RATE_DEG_S = 12;
    /** Locked when within TOLERANCE_DEG and slower than SETTLE_RATE for SETTLE_S; released past RELEASE_DEG. */
    public static double TOLERANCE_DEG = 1.5, RELEASE_DEG = 2.5, SETTLE_RATE_DEG_S = 10, SETTLE_S = 0.08;
    /** While locked, no turn command inside this error band. */
    public static double HOLD_DEADBAND_DEG = 1.0;
    /** Limit on power rise per second (falls are immediate, so braking is never delayed). */
    public static double SLEW_PER_S = 12.0;
    /** Target-rate feed-forward low-pass (0..1) and clamp (rad/s). 0 filter disables it. */
    public static double TARGET_RATE_FILTER = 0.25, TARGET_RATE_MAX = 3.0;
    public static double MAX_SAMPLE_GAP_S = 0.25;
    public static double MAX_MANUAL_OVERRIDE = 0.20;
    /** Wrong-way detection: error above this, commanded power above this, rotating the wrong way faster than this. */
    public static double WRONG_ERR_DEG = 6, WRONG_MIN_POWER = 0.10, WRONG_RATE_DEG_S = 8, WRONG_TIME_S = 0.25;
    public static int MAX_POLARITY_FLIPS = 2;
    /** +1 or -1. Multiplies the output. Learned at runtime; copy into NeuronDrive.CCW_TO_MANUAL_TURN_SIGN to persist. */
    public static double polarity = 1.0;
    /** Total number of times the sign has been auto-flipped since the app started (telemetry). */
    public static int learnedFlips = 0;

    public enum State { OFF, OVERRIDE, INVALID_POSE, INVALID_TARGET, WRONG_TURN_DIRECTION, TRACKING, SETTLING, LOCKED }
    public State state = State.OFF;
    public double desired = Double.NaN, error = Double.NaN, distance = Double.NaN;
    public double pOutput, dOutput, iOutput, ksOutput, targetRate, output;

    private double u;                       // internal command, before polarity
    private double lastTime = Double.NaN, settleStart = Double.NaN, prevDesired = Double.NaN;
    private double wrongTime;
    private boolean locked, directionFault;
    private int flipsThisEngagement;

    public void reset() {
        state = State.OFF;
        output = u = pOutput = dOutput = iOutput = ksOutput = targetRate = 0;
        lastTime = settleStart = prevDesired = Double.NaN;
        wrongTime = 0;
        locked = false;
    }

    private double stop(State reason) { reset(); state = reason; return 0; }

    public double update(boolean requested, boolean poseValid, Pose2D pose, Alliance alliance,
                         double yawRate, double manualTurn, double now) {
        distance = FieldConstants.distanceToHive(pose, alliance);
        desired = FieldConstants.headingToHive(pose, alliance);
        error = MathFunc.finitePose(pose) ? MathFunc.angleWrap(desired - pose.h) : Double.NaN;
        if (!requested) { directionFault = false; flipsThisEngagement = 0; return stop(State.OFF); }
        if (directionFault) return stop(State.WRONG_TURN_DIRECTION);
        if (Math.abs(manualTurn) > MAX_MANUAL_OVERRIDE) return stop(State.OVERRIDE);
        if (!poseValid || !MathFunc.finitePose(pose) || !Double.isFinite(yawRate) || !Double.isFinite(now))
            return stop(State.INVALID_POSE);
        if (!Double.isFinite(error)) return stop(State.INVALID_TARGET);
        double dt = Double.isFinite(lastTime) ? now - lastTime : 0.02;
        if (dt < 0 || dt > MAX_SAMPLE_GAP_S) { stop(State.INVALID_POSE); return 0; }
        if (dt < 1e-3) dt = 1e-3;
        lastTime = now;

        // ---- how fast the Hive bearing is moving (robot translating), filtered ----
        if (Double.isFinite(prevDesired)) {
            double raw = MathFunc.angleWrap(desired - prevDesired) / dt;
            raw = clamp(raw, -TARGET_RATE_MAX, TARGET_RATE_MAX);
            targetRate += TARGET_RATE_FILTER * (raw - targetRate);
        } else targetRate = 0;
        prevDesired = desired;

        double abs = Math.abs(Math.toDegrees(error));
        double relRate = yawRate - targetRate;

        // ---- learn turn polarity: sustained command that rotates the robot the wrong way ----
        // Leaky evidence accumulator (not "uninterrupted"): near +/-180 deg a wrong-way robot makes the
        // error flip sign every few loops, so the evidence must survive brief gaps.
        if (abs > WRONG_ERR_DEG && Math.abs(u) >= WRONG_MIN_POWER
                && Math.signum(u) * relRate < -Math.toRadians(WRONG_RATE_DEG_S)) wrongTime += dt;
        else wrongTime = Math.max(0, wrongTime - 0.5 * dt);
        if (wrongTime >= WRONG_TIME_S) {
            if (flipsThisEngagement >= MAX_POLARITY_FLIPS) { directionFault = true; return stop(State.WRONG_TURN_DIRECTION); }
            polarity = -polarity; learnedFlips++; flipsThisEngagement++;
            u = iOutput = 0; wrongTime = 0; locked = false; settleStart = Double.NaN;
        }

        boolean slow = Math.abs(Math.toDegrees(relRate)) <= SETTLE_RATE_DEG_S;
        pOutput = KP * error;
        dOutput = -KD * relRate;   // derivative on measurement: no target-change kick, no wrap spike

        // ---- lock state machine ----
        if (locked && abs > RELEASE_DEG) locked = false;
        if (!locked && abs <= TOLERANCE_DEG && slow) {
            if (!Double.isFinite(settleStart)) settleStart = now;
            if (now - settleStart >= SETTLE_S) locked = true;
        } else if (!locked) settleStart = Double.NaN;

        double target;
        if (locked) {
            state = State.LOCKED;
            ksOutput = 0; iOutput = 0;
            target = abs <= HOLD_DEADBAND_DEG ? 0 : clamp(pOutput + dOutput, -MAX_TURN, MAX_TURN);
            if (Math.signum(target) != Math.signum(u)) u = 0;
        } else {
            state = abs <= TOLERANCE_DEG ? State.SETTLING : State.TRACKING;
            // Stiction learner: integrate only while stalled away from the target.
            double iTerm = iOutput;
            if (iTerm != 0 && Math.signum(iTerm) != Math.signum(error)) iTerm = 0;
            if (abs > TOLERANCE_DEG * 0.5 && Math.abs(Math.toDegrees(relRate)) < STALL_RATE_DEG_S)
                iTerm += KI * error * dt;
            iOutput = clamp(iTerm, -I_MAX, I_MAX);
            ksOutput = KS * Math.signum(error) * Math.min(1.0, abs / KS_RAMP_DEG);
            target = clamp(pOutput + dOutput + ksOutput + iOutput, -MAX_TURN, MAX_TURN);
        }
        if (!Double.isFinite(target)) return stop(State.INVALID_TARGET);

        // Rises are slew-limited; falls and reversals are immediate so the robot brakes in time.
        if (Math.signum(target) != Math.signum(u) || Math.abs(target) <= Math.abs(u)) u = target;
        else u += clamp(target - u, -SLEW_PER_S * dt, SLEW_PER_S * dt);
        return output = polarity * u;
    }

    public boolean isLocked() { return state == State.LOCKED; }
    public boolean controlsTurn() { return state == State.TRACKING || state == State.SETTLING || state == State.LOCKED; }
    private static double clamp(double x, double min, double max) { return Math.max(min, Math.min(max, x)); }
}
