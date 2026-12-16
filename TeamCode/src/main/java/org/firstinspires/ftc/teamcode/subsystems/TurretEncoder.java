package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Turret angle from an absolute encoder geared faster than the turret (the Melonbotics encoder turns
 * TURRET_ENCODER_RATIO times per turret turn). One encoder turn is only 1/ratio of a turret turn, so the encoder alone
 * can't tell which part of the turret's travel it's in: this counts the encoder's wraps from reading to reading.
 * The first reading (and the first after {@link #resetNear}) picks the wrap that puts the turret closest to a
 * given angle, e.g. forward at INIT or where Auto left it.
 * Readings have to come often enough that the encoder turns less than half a turn between them (the turret less than
 * 60° at 3:1). No hardware, so it can be unit tested.
 */
public class TurretEncoder {
    private static final double TWO_PI = 2 * Math.PI;

    private final double ratio;
    private double zero;
    private double near = 0;
    private boolean placed = false;
    private double lastReading;
    private double total; // encoder radians, unwrapped, from `zero`

    /**
     * @param ratio encoder turns per turret turn
     * @param zero  encoder reading (radians, 0 to 2π) with the turret at 0
     */
    public TurretEncoder(double ratio, double zero) {
        this.ratio = ratio;
        this.zero = zero;
    }

    /** The encoder reading at turret 0 changed (e.g. edited live in a tuner): the next reading places the turret again. */
    public void setZero(double zero) {
        if (zero == this.zero) return;
        double turret = placed ? turretAngle() : near;
        this.zero = zero;
        resetNear(turret);
    }

    /** The next reading picks the wrap that puts the turret closest to this angle (radians). */
    public void resetNear(double turretAngle) {
        near = turretAngle;
        placed = false;
    }

    /**
     * @param reading encoder angle, radians (any range; it's taken modulo 2π)
     * @return turret angle, radians
     */
    public double update(double reading) {
        reading = wrap(reading);
        if (!placed) {
            // total = reading - zero + 2πk, with k putting total / ratio nearest `near`
            double base = reading - zero;
            double k = Math.round((near * ratio - base) / TWO_PI);
            total = base + k * TWO_PI;
            placed = true;
        } else {
            double delta = reading - lastReading;
            if (delta > Math.PI) delta -= TWO_PI;
            else if (delta < -Math.PI) delta += TWO_PI;
            total += delta;
        }
        lastReading = reading;
        return turretAngle();
    }

    /** Turret angle as of the last reading, radians. */
    public double turretAngle() {
        return total / ratio;
    }

    /** Angle into [0, 2π). */
    public static double wrap(double angle) {
        double a = angle % TWO_PI;
        return a < 0 ? a + TWO_PI : a;
    }
}
