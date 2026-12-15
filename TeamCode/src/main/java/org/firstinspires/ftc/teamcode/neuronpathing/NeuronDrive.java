package org.firstinspires.ftc.teamcode.neuronpathing;

import static org.firstinspires.ftc.teamcode.neuronpathing.MathFunc.angleWrap;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;


/**
 * Neuron Pathing's mecanum drivetrain + path follower.
 *
 * Call update() every loop. NeuronDrive will drive a spline (pure pursuit with
 * centripetal correction) if one is active via followSpline()/splineToPoint(),
 * otherwise it holds/approaches the last commanded point with a PID
 * (goToPoint()). Pose comes from a NeuronLocalizer you construct and configure
 * for your own robot's odometry pod placement.
 *
 * This class intentionally only knows about driving and following paths -- no
 * game-specific state (scoring zones, alliance targets, other subsystems).
 * Keep that in your own robot/subsystem classes and read drive.pose from here.
 */
public class NeuronDrive {
    public enum DriveState {
        DRIVE,      // plain teleop / manual control, follower is idle
        PID,        // approaching a single target point
        HOLD_POS,   // arrived, holding position
        CLOSEPID,   // fine correction after arriving
        PARK,       // follower fully disabled
        SPLINE      // actively pursuing a Spline
    }

    public DriveState driveState = DriveState.DRIVE;

    /** Reverse all four wheel power commands (TeleOp and Autonomous). */
    public static double DRIVE_POWER_SIGN = -1.0;
    // Keep manual controls and the previous global inversion unchanged. Verify this sign
    // with Pinpoint: a positive CCW request must increase measured heading.
    public static double CCW_TO_MANUAL_TURN_SIGN = -1.0;
    public static double FIELD_LEFT_TO_MANUAL_STRAFE_SIGN = -1.0;
    public static double FIELD_FORWARD_TO_MANUAL_FORWARD_SIGN = 1.0;
    public double lastTurnCommand = 0;

    public final NeuronLocalizer localizer;
    private final DcMotorEx frontLeft, frontRight, backLeft, backRight;

    public Pose2D pose = new Pose2D(0, 0, 0);

    public double strafeError, forwardError, hError;
    private Pose2D targetPoint = new Pose2D(0, 0, 0);
    private boolean goThroughPoint = false;
    private double maxSpeed = 1;

    private final double trackWidth;

    // ---- tunable follower constants (see docs/tuning.md) ----------------------
    /** Pure-pursuit lookahead distance along the spline, in inches. Smaller cuts corners
     *  tighter but can oscillate; larger drives smoother but wider. */
    public static double lookaheadIn = 14;
    /** Distance from the spline's final point at which NeuronDrive stops pure-pursuit
     *  and hands off to the point-holding PID, in inches. */
    public static double splineEndRadiusIn = 14;
    /** Centripetal correction strength while cornering on a spline. Raise if the robot
     *  cuts inside curves; lower if it overshoots/oscillates on curves. */
    public static double centripetalGain = 0.3;
    /** How close (inches / degrees) counts as "arrived" for goToPoint(). */
    public static double pointToleranceIn = 5, headingToleranceDeg = 5;
    /** Tighter tolerance used for the final settle after atPoint() (CLOSEPID). */
    public static double closePointToleranceIn = 2, closeHeadingToleranceDeg = 2;

    public Spline spline = null;
    private int splineIndex = 0;
    private boolean reversedSpline = false;

    public static double strafeP = 0.12, strafeI = 0, strafeD = 0.013;
    public static double forwardP = 0.1, forwardI = 0, forwardD = 0.015;
    public static double hP = 0.05, hI = 0, hD = 0.003;

    public final PID pidForward = new PID(forwardP, forwardI, forwardD);
    public final PID pidStrafe = new PID(strafeP, strafeI, strafeD);
    public final PID pidH = new PID(hP, hI, hD);

    /**
     * @param trackWidthIn distance between left and right wheel contact points, in inches.
     *                     Used for the spline pursuit turn-rate calculation.
     */
    public NeuronDrive(HardwareMap hwMap, NeuronLocalizer localizer, double trackWidthIn,
                        String frontLeftName, String frontRightName,
                        String backLeftName, String backRightName) {
        this.localizer = localizer;
        this.trackWidth = trackWidthIn;

        frontLeft = hwMap.get(DcMotorEx.class, frontLeftName);
        frontRight = hwMap.get(DcMotorEx.class, frontRightName);
        backLeft = hwMap.get(DcMotorEx.class, backLeftName);
        backRight = hwMap.get(DcMotorEx.class, backRightName);

        for (DcMotorEx motor : new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        }

        // 9324 chassis: invert the previous motor directions to correct
        // backward movement when commanding forward. The two sides remain
        // opposed, as required for this mirrored mecanum motor layout.
        frontLeft.setDirection(DcMotorEx.Direction.FORWARD);
        backLeft.setDirection(DcMotorEx.Direction.FORWARD);
        frontRight.setDirection(DcMotorEx.Direction.REVERSE);
        backRight.setDirection(DcMotorEx.Direction.REVERSE);
    }

    /** Convenience constructor with the common "frontLeft/frontRight/backLeft/backRight" hardware config names. */
    public NeuronDrive(HardwareMap hwMap, NeuronLocalizer localizer, double trackWidthIn) {
        this(hwMap, localizer, trackWidthIn, "frontLeft", "frontRight", "backLeft", "backRight");
    }

    /** Call once per loop. Drives the active spline or holds the last target point. */
    public void update() {
        pose = localizer.getPose();

        if (driveState == DriveState.DRIVE) return;
        if (driveState == DriveState.PARK || !localizer.isReady()) {
            lastTurnCommand = 0;
            setDrivePower(0, 0, 0, 0);
            return;
        }
        if (spline != null) {
            splineIndex = Math.min(spline.points.size() - 1, splineIndex);

            while (splineIndex < spline.points.size() - 1
                    && spline.points.get(splineIndex).distanceToPoint(pose) < lookaheadIn) {
                splineIndex++;
            }
            targetPoint = spline.points.get(Math.min(spline.points.size() - 1, splineIndex));

            if (spline.points.get(spline.points.size() - 1).distanceToPoint(pose) < splineEndRadiusIn) {
                driveState = DriveState.PID;
                targetPoint = spline.points.get(spline.points.size() - 1);
                spline = null;
                splineIndex = 0;
                reversedSpline = false;
            } else {
                driveState = DriveState.SPLINE;
                targetPoint.h = spline.points.get(Math.min(spline.points.size() - 1, splineIndex)).h;
            }
        }

        if (!MathFunc.finitePose(targetPoint)) { stop(); return; }

        double xError = targetPoint.x - pose.x;
        double yError = targetPoint.y - pose.y;
        double cosH = Math.cos(pose.h);
        double sinH = Math.sin(pose.h);

        strafeError = -xError * sinH + yError * cosH;
        forwardError = xError * cosH + yError * sinH;
        hError = Math.toDegrees(angleWrap(targetPoint.h - pose.h));

        switch (driveState) {
            case SPLINE:
                driveSpline();
                break;
            case PID:
                pidToPoint();
                if (atPoint() && !goThroughPoint) {
                    driveState = DriveState.CLOSEPID;
                } else if (atPoint()) {
                    driveState = DriveState.HOLD_POS;
                }
                break;
            case HOLD_POS:
                pidToPoint();
                break;
            case CLOSEPID:
                pidToPoint();
                if (atClosePoint()) {
                    driveState = DriveState.HOLD_POS;
                }
                break;
            case DRIVE:
            case PARK:
                break;
        }
    }

    private void driveSpline() {
        // Curvature of the circular arc from the robot to the lookahead point:
        // (x^2 + y^2) / (2y), in the robot's local frame (strafe = local x, forward = local y).
        double ppRad;
        if (Math.abs(strafeError) < 0.001) {
            ppRad = 1e6; // effectively straight ahead
        } else {
            ppRad = (strafeError * strafeError + forwardError * forwardError) / (2 * strafeError);
        }

        double speed = 0.7 + 0.3 * Math.min(Math.abs(ppRad), 200) / 200;
        double targetFwd = speed * (reversedSpline ? -1.0 : 1.0);
        double turn = Range.clip(targetFwd * trackWidth / ppRad, -0.9, 0.9);

        // Re-find the closest spline point (not the lookahead point) for cross-track strafe correction.
        int index = splineIndex;
        double prevDist = pose.distanceToPoint(targetPoint);
        double dist = pose.distanceToPoint(spline.points.get(index));
        while (index > 0 && prevDist > dist) {
            index--;
            prevDist = dist;
            dist = pose.distanceToPoint(spline.points.get(index));
        }

        Pose2D closeTarget = spline.points.get(index);
        double xErr = pose.x - closeTarget.x;
        double yErr = pose.y - closeTarget.y;
        double crossTrackError = -xErr * Math.sin(closeTarget.h) + yErr * Math.cos(closeTarget.h);
        double strafe = Range.clip(Math.abs(crossTrackError) > 2 ? -crossTrackError * 0.01 : 0, -0.2, 0.2);
        double centripetal = centripetalGain * targetFwd * targetFwd / ppRad;

        setMecanumPowers(targetFwd, turn, centripetal, strafe);
    }

    private void pidToPoint() {
        pidH.updatePID(hP, hI, hD);
        pidStrafe.updatePID(strafeP, strafeI, strafeD);
        pidForward.updatePID(forwardP, forwardI, forwardD);

        double strafe = pidStrafe.update(strafeError);
        double forward = pidForward.update(forwardError);
        double turn = pidH.updateHeading(hError, localizer.getAngularVelocityDegPerSec());

        commandRobot(forward * FIELD_FORWARD_TO_MANUAL_FORWARD_SIGN,
                strafe * FIELD_LEFT_TO_MANUAL_STRAFE_SIGN, ccwToManual(turn), false);
    }

    private void setMecanumPowers(double forward, double turn, double centripetal, double strafe) {
        commandRobot(forward * FIELD_FORWARD_TO_MANUAL_FORWARD_SIGN,
                (centripetal + strafe) * FIELD_LEFT_TO_MANUAL_STRAFE_SIGN, ccwToManual(turn), false);
    }

    public static double ccwToManual(double ccw) { return ccw * CCW_TO_MANUAL_TURN_SIGN; }

    public void manualMode() {
        spline = null;
        driveState = DriveState.DRIVE;
        maxSpeed = 1;
    }

    public void stop() {
        spline = null;
        driveState = DriveState.PARK;
        lastTurnCommand = 0;
        setDrivePower(0, 0, 0, 0);
    }

    /** Driver-space inputs: +forward, +right, +right-stick turn. Preserve rotation when aiming. */
    private void commandRobot(double forward, double right, double turn, boolean prioritizeTurn) {
        if (!Double.isFinite(forward) || !Double.isFinite(right) || !Double.isFinite(turn)) {
            lastTurnCommand = 0;
            setDrivePower(0, 0, 0, 0);
            return;
        }
        if (prioritizeTurn) turn = Range.clip(turn, -1, 1);
        double sum = Math.abs(forward) + Math.abs(right);
        if (prioritizeTurn && sum > 1 - Math.abs(turn)) {
            double scale = (1 - Math.abs(turn)) / sum;
            forward *= scale; right *= scale;
        }
        double norm = Math.max(1, Math.abs(forward) + Math.abs(right) + Math.abs(turn));
        lastTurnCommand = turn / norm * maxSpeed;
        setDrivePower(normalize(forward + right + turn, forward - right - turn,
                forward - right + turn, forward + right - turn));
    }

    /** Heading controller output is physical CCW, independent of joystick convention. */
    public void aimDrive(double forward, double right, double ccw, double relativeHeading) {
        manualMode();
        double[] xy = fieldToRobot(forward, right, relativeHeading);
        commandRobot(xy[0], xy[1] * 1.1, ccwToManual(ccw), true);
    }

    /** CCW-positive heading; driver x is right, driver y is forward. */
    public static double[] fieldToRobot(double forward, double right, double h) {
        return new double[]{forward * Math.cos(h) - right * Math.sin(h),
                right * Math.cos(h) + forward * Math.sin(h)};
    }

    private double[] normalize(double lF, double rF, double lB, double rB) {
        double max = Math.max(Math.abs(lF), Math.max(Math.abs(rF), Math.max(Math.abs(lB), Math.abs(rB))));
        if (max > 1.0) {
            lF /= max; rF /= max; lB /= max; rB /= max;
        }
        return new double[]{lF, rF, lB, rB};
    }

    public void setDrivePower(double[] p) {
        setDrivePower(p[0] * maxSpeed, p[1] * maxSpeed, p[2] * maxSpeed, p[3] * maxSpeed);
    }

    public void setDrivePower(double lFPower, double rFPower, double lBPower, double rBPower) {
        if (!Double.isFinite(lFPower) || !Double.isFinite(rFPower) || !Double.isFinite(lBPower)
                || !Double.isFinite(rBPower) || !Double.isFinite(DRIVE_POWER_SIGN)) {
            frontLeft.setPower(0); frontRight.setPower(0); backLeft.setPower(0); backRight.setPower(0);
            return;
        }
        frontLeft.setPower(Range.clip(lFPower * DRIVE_POWER_SIGN, -maxSpeed, maxSpeed));
        frontRight.setPower(Range.clip(rFPower * DRIVE_POWER_SIGN, -maxSpeed, maxSpeed));
        backLeft.setPower(Range.clip(lBPower * DRIVE_POWER_SIGN, -maxSpeed, maxSpeed));
        backRight.setPower(Range.clip(rBPower * DRIVE_POWER_SIGN, -maxSpeed, maxSpeed));
    }

    /** Basic robot-centric mecanum drive from gamepad sticks -- for a manual TeleOp. */
    public void drive(Gamepad gamepad) {
        manualMode();
        double forward = -gamepad.left_stick_y;
        double strafe = gamepad.left_stick_x;
        double turn = gamepad.right_stick_x;

        commandRobot(forward, strafe, turn, false);
    }

    /**
     * Field-centric mecanum drive.
     * @param mirrored flip forward/back field heading, e.g. for a mirrored red/blue alliance start
     */
    public void fieldCentric(Gamepad gamepad, double headingRad, boolean mirrored) {
        fieldCentric(-gamepad.left_stick_y, gamepad.left_stick_x, gamepad.right_stick_x,
                headingRad + (mirrored ? Math.PI : 0));
    }

    /**
     * Field-centric mecanum drive from raw values instead of a gamepad, for when something
     * other than the right stick does the turning (e.g. auto-aim).
     * @param y forward, -1..1
     * @param x strafe right, -1..1
     * @param rx turn, -1..1, same sign as the right stick's x
     */
    public void fieldCentric(double y, double x, double rx, double h) {
        manualMode();
        double[] xy = fieldToRobot(y, x, h);
        commandRobot(xy[0], xy[1] * 1.1, rx, false);
    }

    public boolean atPoint() {
        return Math.abs(strafeError) < pointToleranceIn && Math.abs(forwardError) < pointToleranceIn
                && Math.abs(hError) < headingToleranceDeg;
    }

    public boolean atClosePoint() {
        return Math.abs(strafeError) < closePointToleranceIn && Math.abs(forwardError) < closePointToleranceIn
                && Math.abs(hError) < closeHeadingToleranceDeg;
    }

    public boolean isBusy() {
        return driveState != DriveState.PARK && driveState != DriveState.HOLD_POS;
    }

    /** Drive straight to a single point using the PID hold controller (no spline). */
    public void goToPoint(Pose2D targetPose, boolean driveThrough, double maxSpeed) {
        spline = null;
        pidH.reset(); pidForward.reset(); pidStrafe.reset();
        targetPoint = targetPose;
        driveState = DriveState.PID;
        goThroughPoint = driveThrough;
        this.maxSpeed = Double.isFinite(maxSpeed) ? Range.clip(maxSpeed, 0, 1) : 0;
    }

    /** Follow an arbitrary pre-built Spline (see Neuron Path Planner for building one visually). */
    public void followSpline(Spline spline, boolean driveThrough) {
        if (spline == null || spline.points.isEmpty()) { stop(); return; }
        pidH.reset(); pidForward.reset(); pidStrafe.reset();
        this.spline = spline;
        splineIndex = 0;
        driveState = DriveState.SPLINE;
        goThroughPoint = driveThrough;
    }

    /** Convenience: spline directly from the current pose to a single target pose. */
    public void splineToPoint(Pose2D pose, boolean driveThrough, boolean reversed, double factor, double maxSpeed) {
        Spline s = new Spline();
        s.addPoint(this.pose, reversed, 1);
        s.addPoint(pose, reversed, factor);
        reversedSpline = reversed;
        this.maxSpeed = Double.isFinite(maxSpeed) ? Range.clip(maxSpeed, 0, 1) : 0;
        followSpline(s, driveThrough);
    }

    public void relocalize(double x, double y, double hDeg) {
        localizer.setPosition(new Pose2D(x, y, Math.toRadians(hDeg)));
    }
}
