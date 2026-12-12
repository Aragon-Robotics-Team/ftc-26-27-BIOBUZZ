package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;

import org.junit.Test;

public class TurretServoMapTest {
    private static final double EPS = 1e-9;

    @Test
    public void fitFindsTheLineThroughNoisyPointsAndTheWorstMiss() {
        double zero = 0.495, degPerUnit = 337.6;
        double[] positions = new double[13], angles = new double[13];
        for (int i = 0; i < 13; i++) {
            double deg = -90 + 15 * i;
            positions[i] = zero + deg / degPerUnit;
            // ±0.5° alternating, and one point 2° off
            angles[i] = Math.toRadians(deg + (i % 2 == 0 ? 0.5 : -0.5) + (i == 6 ? 2 : 0));
        }
        TurretServoMap.Calibration c = TurretServoMap.fit(positions, angles);
        assertNotNull(c);
        assertEquals(degPerUnit, c.degPerUnit, 1.5);
        assertEquals(zero, c.zero, 0.002);
        assertEquals(2.5, c.worstErrorDeg, 0.3);
    }

    @Test
    public void fitNeedsTheTurretToMove() {
        assertNull(TurretServoMap.fit(new double[] {0.4, 0.6}, new double[] {0.1, 0.1}));
        assertNull(TurretServoMap.fit(new double[] {0.5, 0.5}, new double[] {0.1, 0.3}));
        assertNull(TurretServoMap.fit(new double[] {0.5}, new double[] {0.1}));
    }

    @Test
    public void forwardIsTheZeroPosition() {
        assertEquals(0.5634, TurretServoMap.position(0, 0.5634, 355), EPS);
    }

    @Test
    public void positionAndAngleAreInverses() {
        for (double deg = -180; deg <= 135; deg += 15) {
            double p = TurretServoMap.position(Math.toRadians(deg), 0.5634, 355);
            assertEquals(deg, Math.toDegrees(TurretServoMap.angle(p, 0.5634, 355)), 1e-9);
        }
    }

    @Test
    public void defaultMappingKeepsTheSoftLimitsInsideTheServoRange() {
        // -180° and +135° must both land strictly inside 0..1, or the servo can't reach them
        double min = TurretServoMap.position(Math.toRadians(-180), 0.5634, 355);
        double max = TurretServoMap.position(Math.toRadians(135), 0.5634, 355);
        assertEquals(0.0563, min, 1e-3);
        assertEquals(0.9437, max, 1e-3);
    }

    @Test
    public void negativeScaleTurnsTheOtherWay() {
        assertEquals(0.4, TurretServoMap.position(Math.toRadians(35.5), 0.5, -355), EPS);
    }

    @Test
    public void positionIsClippedToTheServoRange() {
        assertEquals(1, TurretServoMap.position(Math.toRadians(400), 0.5, 355), EPS);
        assertEquals(0, TurretServoMap.position(Math.toRadians(-400), 0.5, 355), EPS);
    }

    @Test
    public void calibrateRecoversTheLine() {
        double zero = 0.55, degPerUnit = 340;
        double p1 = 0.45, p2 = 0.65;
        TurretServoMap.Calibration c = TurretServoMap.calibrate(
                p1, TurretServoMap.angle(p1, zero, degPerUnit), p2, TurretServoMap.angle(p2, zero, degPerUnit));
        assertNotNull(c);
        assertEquals(zero, c.zero, 1e-9);
        assertEquals(degPerUnit, c.degPerUnit, 1e-9);
    }

    @Test
    public void calibrateFindsAReversedServo() {
        TurretServoMap.Calibration c = TurretServoMap.calibrate(0.4, Math.toRadians(30), 0.6, Math.toRadians(-40));
        assertNotNull(c);
        assertEquals(-350, c.degPerUnit, 1e-9);
        assertEquals(0.4 + 30.0 / 350, c.zero, 1e-9);
    }

    @Test
    public void calibrateRejectsNoMovement() {
        assertNull(TurretServoMap.calibrate(0.4, 0.1, 0.4, 0.2));
        assertNull(TurretServoMap.calibrate(0.4, 0.1, 0.6, 0.1));
    }
}
