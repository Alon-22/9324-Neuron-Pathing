package org.firstinspires.ftc.teamcode.neuronpathing;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/**
 * Wraps the goBILDA Pinpoint odometry computer and exposes it as a Neuron Pathing
 * Pose2D source. The Pinpoint driver ships with the FTC SDK itself (Hardware
 * module), so no extra dependency is needed beyond the stock FtcRobotController.
 *
 * Configure xOffset/yOffset/podType/encoderDirections for your robot in the
 * constructor call in your OpMode or drive class -- these are NOT hardcoded
 * here, unlike a from-scratch Pinpoint wrapper, since every robot's pod
 * placement is different.
 */
public class NeuronLocalizer {
    private final Telemetry telemetry;
    public final GoBildaPinpointDriver pinpoint;
    private boolean calibrated = false;
    private boolean sampleValid = false;
    private long sampleTime;
    private String status = "NOT_SAMPLED";
    private double yawRateRad = Double.NaN;
    /** A single dropped/bad Pinpoint read only pauses aiming; the field reference is lost only if reads stay bad this long. */
    public static double REFERENCE_LOSS_S = 1.0;
    private long invalidSinceNs = 0;
    // Process-local handoff only. Never assumes that a zero pose is a field reference.
    private static boolean fieldReferenceKnown = false;
    private static org.firstinspires.ftc.teamcode.FieldConstants.Alliance referenceAlliance;
    public static boolean hasFieldReference() { return fieldReferenceKnown; }
    public static org.firstinspires.ftc.teamcode.FieldConstants.Alliance referenceAlliance() { return referenceAlliance; }
    public static void confirmFieldReference(org.firstinspires.ftc.teamcode.FieldConstants.Alliance alliance) {
        fieldReferenceKnown = alliance != null; referenceAlliance = alliance;
    }
    public static void clearFieldReference() { fieldReferenceKnown = false; referenceAlliance = null; }
    public boolean isReady() { return calibrated && sampleValid && System.nanoTime() - sampleTime <= 250000000L; }
    public String getStatus() { return status; }
    public double getYawRateRad() { return yawRateRad; }

    public NeuronLocalizer(HardwareMap hwMap, Telemetry telemetry, String deviceName,
                            double xOffsetMm, double yOffsetMm,
                            GoBildaPinpointDriver.GoBildaOdometryPods podType,
                            GoBildaPinpointDriver.EncoderDirection xEncoderDirection,
                            GoBildaPinpointDriver.EncoderDirection yEncoderDirection) {
        this.telemetry = telemetry;
        pinpoint = hwMap.get(GoBildaPinpointDriver.class, deviceName);

        pinpoint.setOffsets(xOffsetMm, yOffsetMm, DistanceUnit.MM);
        pinpoint.setEncoderResolution(podType);
        pinpoint.setEncoderDirections(xEncoderDirection, yEncoderDirection);
    }

    /** Convenience constructor using the goBILDA 4-bar pod and the "pinpoint" device name. */
    public NeuronLocalizer(HardwareMap hwMap, Telemetry telemetry, double xOffsetMm, double yOffsetMm) {
        this(hwMap, telemetry, "pinpoint", xOffsetMm, yOffsetMm,
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
    }

    public Pose2D getPose() {
        sampleValid = false;
        try {
            pinpoint.update();
            status = String.valueOf(pinpoint.getDeviceStatus());
            org.firstinspires.ftc.robotcore.external.navigation.Pose2D position = pinpoint.getPosition();
            Pose2D pose = new Pose2D(position.getX(DistanceUnit.INCH), position.getY(DistanceUnit.INCH),
                    position.getHeading(AngleUnit.RADIANS));
            yawRateRad = Math.toRadians(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
            sampleTime = System.nanoTime();
            sampleValid = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                    && MathFunc.finitePose(pose) && Double.isFinite(yawRateRad);
            noteSample(sampleValid);
            return pose;
        } catch (RuntimeException ex) {
            status = "READ_ERROR: " + ex.getClass().getSimpleName();
            yawRateRad = Double.NaN;
            noteSample(false);
            return new Pose2D(Double.NaN, Double.NaN, Double.NaN);
        }
    }

    /** Bad samples pause aiming (isReady() is false) but only a sustained outage discards the field reference. */
    private void noteSample(boolean ok) {
        if (ok) { invalidSinceNs = 0; return; }
        long now = System.nanoTime();
        if (invalidSinceNs == 0) invalidSinceNs = now;
        else if ((now - invalidSinceNs) / 1e9 > REFERENCE_LOSS_S) clearFieldReference();
    }

    public double getAngularVelocityDegPerSec() {
        warnIfNotCalibrated();
        return pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
    }

    public double velX() {
        warnIfNotCalibrated();
        return pinpoint.getVelX(DistanceUnit.INCH);
    }

    public double velY() {
        warnIfNotCalibrated();
        return pinpoint.getVelY(DistanceUnit.INCH);
    }

    public void setPosition(Pose2D pos) {
        sampleValid = false;
        clearFieldReference();
        if (!MathFunc.finitePose(pos)) return;
        org.firstinspires.ftc.robotcore.external.navigation.Pose2D sdkPose =
                new org.firstinspires.ftc.robotcore.external.navigation.Pose2D(
                        DistanceUnit.INCH, pos.x, pos.y, AngleUnit.RADIANS, pos.h);
        try {
            pinpoint.setPosition(sdkPose);
            getPose();
        } catch (RuntimeException ex) {
            status = "SET_POSITION_ERROR: " + ex.getClass().getSimpleName();
        }
    }

    /**
     * Resets position/IMU (resetPos = true) or just recalibrates the IMU, then
     * blocks (briefly) until the Pinpoint reports READY. Call this once during
     * init, BEFORE setPosition() with your starting auto pose.
     */
    public void calibrate(boolean resetPos) {
        calibrated = false;
        sampleValid = false;
        try {
            if (resetPos) {
                clearFieldReference();
                pinpoint.resetPosAndIMU();
            } else {
                pinpoint.recalibrateIMU();
            }

            for (int i = 0; i < 20; i++) {
                try {
                    Thread.sleep(50);
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    clearFieldReference();
                    return;
                }

                pinpoint.update();
                if (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
                    calibrated = true;
                    if (telemetry != null) {
                        telemetry.log().add("Neuron Pathing: Pinpoint calibrated");
                    }
                    return;
                }
            }

        } catch (RuntimeException ex) {
            status = "CALIBRATION_ERROR: " + ex.getClass().getSimpleName();
            clearFieldReference();
            if (telemetry != null) telemetry.log().add(status);
            return;
        }
        clearFieldReference();
        if (telemetry != null) {
            telemetry.log().add("Neuron Pathing: Pinpoint failed to reach READY. Status: "
                    + pinpoint.getDeviceStatus());
        }
    }

    private void warnIfNotCalibrated() {
        if (!calibrated && telemetry != null) {
            telemetry.log().add("Neuron Pathing: reading Pinpoint pose before calibrate() was called");
        }
    }
}
