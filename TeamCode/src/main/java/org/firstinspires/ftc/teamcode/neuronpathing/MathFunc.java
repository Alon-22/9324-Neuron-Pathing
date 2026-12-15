package org.firstinspires.ftc.teamcode.neuronpathing;

public class MathFunc {
    public static double angleWrap(double radians) {
        if (!Double.isFinite(radians)) return Double.NaN;
        double a = radians % (2 * Math.PI);
        return a > Math.PI ? a - 2 * Math.PI : a < -Math.PI ? a + 2 * Math.PI : a;
    }
    public static double angleWrapDegrees(double degrees) {
        if (!Double.isFinite(degrees)) return Double.NaN;
        double a = degrees % 360;
        return a > 180 ? a - 360 : a < -180 ? a + 360 : a;
    }
    public static boolean finitePose(Pose2D p) {
        return p != null && Double.isFinite(p.x) && Double.isFinite(p.y) && Double.isFinite(p.h);
    }
}
