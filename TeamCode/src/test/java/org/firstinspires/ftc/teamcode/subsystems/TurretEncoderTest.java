package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class TurretEncoderTest {
    private static final double RATIO = 3;
    private static final double ZERO = Math.toRadians(200); // encoder reading with the turret forward
    private static final double TOLERANCE = 1e-9;

    /** What the encoder reads with the turret at this angle (degrees). */
    private static double reading(double turretDeg) {
        return TurretEncoder.wrap(ZERO + RATIO * Math.toRadians(turretDeg));
    }

    @Test
    public void firstReadingPicksTheWrapNearestForward() {
        for (double deg : new double[] {0, 30, -30, 55, -55}) {
            TurretEncoder encoder = new TurretEncoder(RATIO, ZERO);
            assertEquals("turret at " + deg, Math.toRadians(deg), encoder.update(reading(deg)), TOLERANCE);
        }
    }

    @Test
    public void countsWrapsAcrossTheWholeTravel() {
        TurretEncoder encoder = new TurretEncoder(RATIO, ZERO);
        encoder.update(reading(0));
        // Out to the right limit and back past the left one, 4° a loop: the encoder wraps several times
        for (double deg = 0; deg >= -112.5; deg -= 4) {
            assertEquals(Math.toRadians(deg), encoder.update(reading(deg)), TOLERANCE);
        }
        for (double deg = -112; deg <= 112.5; deg += 4) {
            assertEquals(Math.toRadians(deg), encoder.update(reading(deg)), TOLERANCE);
        }
    }

    @Test
    public void resetNearPicksTheWrapNearAGivenAngle() {
        // Auto left the turret at 100°: the encoder alone would call that -20° (one wrap is 120° of turret)
        TurretEncoder fresh = new TurretEncoder(RATIO, ZERO);
        assertEquals(Math.toRadians(-20), fresh.update(reading(100)), TOLERANCE);

        TurretEncoder told = new TurretEncoder(RATIO, ZERO);
        told.resetNear(Math.toRadians(100));
        assertEquals(Math.toRadians(100), told.update(reading(100)), TOLERANCE);
        assertEquals(Math.toRadians(70), told.update(reading(70)), TOLERANCE);
    }

    @Test
    public void reversedOrOutOfRangeReadingsWrap() {
        assertEquals(Math.toRadians(350), TurretEncoder.wrap(Math.toRadians(-10)), TOLERANCE);
        assertEquals(Math.toRadians(10), TurretEncoder.wrap(Math.toRadians(370)), TOLERANCE);
    }
}
