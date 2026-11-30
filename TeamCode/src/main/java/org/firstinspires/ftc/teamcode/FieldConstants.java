package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.neuronpathing.MathFunc;
import org.firstinspires.ftc.teamcode.neuronpathing.Pose2D;

/**
 * BIOBUZZ field positions for 9324 TeleOp's auto-aim and field-centric drive, in the same
 * coordinates NeuronLocalizer reports and the Neuron Path Planner draws (inches, radians):
 *   origin at the field center
 *   +x  away from the audience
 *   +y  toward the RED alliance wall; the blue wall is at y = -70.5
 *   heading 0 = facing +x, counter-clockwise positive
 * Same frame and numbers as FTC-2026-2027-Robotics' biobuzz/FieldConstants.java.
 *
 * The Red/Blue BIOBUZZ TeleOps this aim came from use 0-144 corner coordinates instead.
 * Those are this frame turned 180 deg: x_here = 72 - x_theirs, y_here = 72 - y_theirs,
 * heading_here = heading_theirs + 180 deg.
 */
public final class FieldConstants {
    private FieldConstants() {}

    public enum Alliance { RED, BLUE }

    /**
     * Each alliance's HIVE: red at (0, +HIVE_SIDE_IN), blue at (0, -HIVE_SIDE_IN). Scaled off
     * the field diagram, not measured -- check it on a real field. (The Red/Blue TeleOps
     * guessed 12 from a field picture.)
     */
    public static double HIVE_SIDE_IN = 13.5;

    /**
     * Which way the shooter fires relative to the robot's front (the way NeuronDrive drives
     * forward). 180 = out the back, which is how the Red/Blue TeleOps describe this robot
     * (intake in front, shooter in back). If holding A turns the intake toward the HIVE
     * instead of the shooter, set this to 0.
     */
    public static double SHOOTER_HEADING_OFFSET_DEG = 180;

    /**
     * Options resets odometry to the center of the alliance's corner tile -- blue at the
     * audience end of the blue wall, red at the far end of the red wall -- with the shooter
     * end against the alliance wall. Same spots the Red/Blue TeleOps start from.
     */
    public static double RESET_CORNER_IN = 60;

    public static Pose2D hive(Alliance alliance) {
        return new Pose2D(0, alliance == Alliance.RED ? HIVE_SIDE_IN : -HIVE_SIDE_IN, 0);
    }

    /** Robot heading (radians) that points the shooter at this alliance's HIVE. */
    public static double headingToHive(Pose2D robot, Alliance alliance) {
        Pose2D hive = hive(alliance);
        return MathFunc.angleWrap(Math.atan2(hive.y - robot.y, hive.x - robot.x)
                - Math.toRadians(SHOOTER_HEADING_OFFSET_DEG));
    }

    /** Straight-line distance (inches) from the robot's center to this alliance's HIVE. */
    public static double distanceToHive(Pose2D robot, Alliance alliance) {
        return robot.distanceToPoint(hive(alliance));
    }

    /** Field heading that points away from this alliance's drivers: toward the other alliance's wall. */
    public static double driverForwardHeading(Alliance alliance) {
        return Math.toRadians(alliance == Alliance.BLUE ? 90 : -90);
    }

    public static Pose2D resetPose(Alliance alliance) {
        double corner = alliance == Alliance.BLUE ? -RESET_CORNER_IN : RESET_CORNER_IN;
        // Shooter end against the alliance wall, so the shot direction points at that wall.
        double shotHeading = Math.toRadians(alliance == Alliance.BLUE ? -90 : 90);
        return new Pose2D(corner, corner,
                MathFunc.angleWrap(shotHeading - Math.toRadians(SHOOTER_HEADING_OFFSET_DEG)));
    }

    /** Which alliance's half of the field a pose is on: red is y > 0. */
    public static Alliance sideOf(Pose2D pose) {
        return pose.y > 0 ? Alliance.RED : Alliance.BLUE;
    }
}
