package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Turret angle to servo position and back, for the turret's Axons in servo (POSITION) mode. The gearing is 1:1, so
 * the mapping is a straight line: position = zero + degrees / degPerUnit, where zero is the servo position with the
 * turret facing forward and degPerUnit the turret degrees per 1.0 of servo position (negative if a higher position turns
 * it clockwise). {@link #calibrate} finds both from two positions and the angles the encoder read there. No hardware, so
 * it's unit tested.
 */
public final class TurretServoMap {
    private TurretServoMap() {}

    /** Servo position for a turret angle (radians), kept to 0..1. */
    public static double position(double angleRadians, double zero, double degPerUnit) {
        return clip01(zero + Math.toDegrees(angleRadians) / degPerUnit);
    }

    /** Turret angle (radians) the servo is sent to at a position: the inverse of {@link #position}. */
    public static double angle(double position, double zero, double degPerUnit) {
        return Math.toRadians((position - zero) * degPerUnit);
    }

    /**
     * The turret angle limits (radians, {min, max}): [minAngle, maxAngle], narrowed to the angles the servo reaches
     * between minPosition and maxPosition (either way round, whatever degPerUnit's sign). If the two don't overlap
     * (a misconfiguration), both are the nearest end of the servo's range.
     */
    public static double[] angleLimits(double minAngle, double maxAngle, double minPosition, double maxPosition,
                                       double zero, double degPerUnit) {
        double a = angle(minPosition, zero, degPerUnit), b = angle(maxPosition, zero, degPerUnit);
        double min = Math.max(minAngle, Math.min(a, b)), max = Math.min(maxAngle, Math.max(a, b));
        if (min > max) {
            double end = min > Math.max(a, b) ? Math.max(a, b) : Math.min(a, b);
            min = max = end;
        }
        return new double[] {min, max};
    }

    /** What {@link #calibrate} or {@link #fit} found. */
    public static final class Calibration {
        public final double zero, degPerUnit;
        /** {@link #fit}: the furthest any point is from the line (degrees). NaN from {@link #calibrate}. */
        public final double worstErrorDeg;

        Calibration(double zero, double degPerUnit) {
            this(zero, degPerUnit, Double.NaN);
        }

        Calibration(double zero, double degPerUnit, double worstErrorDeg) {
            this.zero = zero;
            this.degPerUnit = degPerUnit;
            this.worstErrorDeg = worstErrorDeg;
        }
    }

    /**
     * The least-squares line through many (servo position, measured turret angle) points, or null if there are fewer
     * than two points, the positions are all the same or the turret didn't move.
     */
    public static Calibration fit(double[] positions, double[] anglesRadians) {
        int n = Math.min(positions.length, anglesRadians.length);
        if (n < 2) return null;
        double meanP = 0, meanDeg = 0;
        for (int i = 0; i < n; i++) {
            meanP += positions[i] / n;
            meanDeg += Math.toDegrees(anglesRadians[i]) / n;
        }
        double spp = 0, spd = 0, sdd = 0;
        for (int i = 0; i < n; i++) {
            double dp = positions[i] - meanP, dd = Math.toDegrees(anglesRadians[i]) - meanDeg;
            spp += dp * dp;
            spd += dp * dd;
            sdd += dd * dd;
        }
        if (spp < 1e-12 || sdd < 1e-6) return null;
        double degPerUnit = spd / spp;
        if (Math.abs(degPerUnit) < 1e-6) return null;
        double zero = meanP - meanDeg / degPerUnit;
        double worst = 0;
        for (int i = 0; i < n; i++) {
            double predicted = (positions[i] - zero) * degPerUnit;
            worst = Math.max(worst, Math.abs(Math.toDegrees(anglesRadians[i]) - predicted));
        }
        return new Calibration(zero, degPerUnit, worst);
    }

    /**
     * The line through two (servo position, measured turret angle) points, or null if the two positions are the same or
     * the turret didn't move between them.
     *
     * @param angle1Radians where the encoder put the turret with the servos at position1
     */
    public static Calibration calibrate(double position1, double angle1Radians, double position2, double angle2Radians) {
        double dp = position2 - position1;
        double dDeg = Math.toDegrees(angle2Radians - angle1Radians);
        if (Math.abs(dp) < 1e-6 || Math.abs(dDeg) < 1e-3) return null;
        double degPerUnit = dDeg / dp;
        return new Calibration(position1 - Math.toDegrees(angle1Radians) / degPerUnit, degPerUnit);
    }

    private static double clip01(double x) {
        return Math.max(0, Math.min(1, x));
    }
}
