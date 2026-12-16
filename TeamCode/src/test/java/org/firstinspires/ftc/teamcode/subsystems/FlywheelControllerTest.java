package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.RobotConstants;
import org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.FlywheelControl;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class FlywheelControllerTest {
    private static final double TOP_SPEED_12V = 1850; // ticks/sec at full power on 12 V
    private static final double TIME_CONSTANT = 0.4;  // s, motor + flywheel
    private static final double TARGET = 1609;

    private FlywheelControl savedControl;
    private double savedKv, savedKs, savedKp, savedKi, savedKd, savedKpBelow, savedKpAbove;

    @Before
    public void save() {
        savedControl = RobotConstants.Launcher.FLYWHEEL_CONTROL;
        savedKv = RobotConstants.Launcher.FLYWHEEL_KV;
        savedKs = RobotConstants.Launcher.FLYWHEEL_KS;
        savedKp = RobotConstants.Launcher.FLYWHEEL_KP;
        savedKi = RobotConstants.Launcher.FLYWHEEL_KI;
        savedKd = RobotConstants.Launcher.FLYWHEEL_KD;
        savedKpBelow = RobotConstants.Launcher.FLYWHEEL_KP_BELOW;
        savedKpAbove = RobotConstants.Launcher.FLYWHEEL_KP_ABOVE;
        RobotConstants.Launcher.FLYWHEEL_KV = 1 / TOP_SPEED_12V;
        RobotConstants.Launcher.FLYWHEEL_KS = 0;
        RobotConstants.Launcher.FLYWHEEL_KP = 2 / TOP_SPEED_12V;
        RobotConstants.Launcher.FLYWHEEL_KI = 0;
        RobotConstants.Launcher.FLYWHEEL_KD = 0;
        RobotConstants.Launcher.FLYWHEEL_KP_BELOW = 10 / TOP_SPEED_12V;
        RobotConstants.Launcher.FLYWHEEL_KP_ABOVE = 3 / TOP_SPEED_12V;
    }

    @After
    public void restore() {
        RobotConstants.Launcher.FLYWHEEL_CONTROL = savedControl;
        RobotConstants.Launcher.FLYWHEEL_KV = savedKv;
        RobotConstants.Launcher.FLYWHEEL_KS = savedKs;
        RobotConstants.Launcher.FLYWHEEL_KP = savedKp;
        RobotConstants.Launcher.FLYWHEEL_KI = savedKi;
        RobotConstants.Launcher.FLYWHEEL_KD = savedKd;
        RobotConstants.Launcher.FLYWHEEL_KP_BELOW = savedKpBelow;
        RobotConstants.Launcher.FLYWHEEL_KP_ABOVE = savedKpAbove;
    }

    /** First-order flywheel: speed heads for power × the top speed at this voltage. */
    private static double step(double velocity, double power, double volts, double dt) {
        double heading = power * TOP_SPEED_12V * volts / 12;
        return velocity + (heading - velocity) * (1 - Math.exp(-dt / TIME_CONSTANT));
    }

    /** Speed after `seconds` of control from `start`, with a loop every `dt`. */
    private static double run(FlywheelController controller, double start, double volts, double dt, double seconds) {
        double velocity = start;
        for (double t = 0; t < seconds; t += dt) {
            velocity = step(velocity, controller.power(TARGET, velocity, volts, dt), volts, dt);
        }
        return velocity;
    }

    @Test
    public void pidfHoldsTargetOnAFreshOrTiredBattery() {
        RobotConstants.Launcher.FLYWHEEL_CONTROL = FlywheelControl.PIDF;
        for (double volts : new double[]{14, 12.5}) {
            double velocity = run(new FlywheelController(), 0, volts, 0.02, 3);
            assertEquals("at " + volts + " V", TARGET, velocity, 5);
        }
    }

    @Test
    public void bangBangRecoversFasterThanPidf() {
        // A ball takes 15% of the speed: how much is back after 0.15 s, at a 20 ms loop?
        double dip = 0.85 * TARGET;
        RobotConstants.Launcher.FLYWHEEL_CONTROL = FlywheelControl.PIDF;
        double pidf = run(new FlywheelController(), dip, 12.5, 0.02, 0.15);
        RobotConstants.Launcher.FLYWHEEL_CONTROL = FlywheelControl.BANG_BANG;
        double bangBang = run(new FlywheelController(), dip, 12.5, 0.02, 0.15);
        assertTrue("PIDF " + pidf + ", bang-bang " + bangBang, bangBang > pidf);
        // And bang-bang still settles at the target, not above it
        assertEquals(TARGET, run(new FlywheelController(), 0, 12.5, 0.02, 3), 0.02 * TARGET);
    }

    @Test
    public void hybridRecoversLikeBangBangAndHoldsLikePidf() {
        double dip = 0.85 * TARGET;
        RobotConstants.Launcher.FLYWHEEL_CONTROL = FlywheelControl.PIDF;
        double pidf = run(new FlywheelController(), dip, 12.5, 0.02, 0.15);
        RobotConstants.Launcher.FLYWHEEL_CONTROL = FlywheelControl.HYBRID;
        double hybrid = run(new FlywheelController(), dip, 12.5, 0.02, 0.15);
        assertTrue("PIDF " + pidf + ", hybrid " + hybrid, hybrid > pidf);
        // Full power only well below target; near it, the same power as PIDF
        FlywheelController controller = new FlywheelController();
        assertEquals(1, controller.power(TARGET, TARGET - 2 * RobotConstants.Launcher.FLYWHEEL_FULL_POWER_ERROR, 12, 0.02), 0);
        double near = new FlywheelController().power(TARGET, TARGET - 10, 12, 0.02);
        RobotConstants.Launcher.FLYWHEEL_CONTROL = FlywheelControl.PIDF;
        assertEquals(new FlywheelController().power(TARGET, TARGET - 10, 12, 0.02), near, 1e-9);
        RobotConstants.Launcher.FLYWHEEL_CONTROL = FlywheelControl.HYBRID;
        assertEquals(TARGET, run(new FlywheelController(), 0, 12.5, 0.02, 3), 5);
    }

    @Test
    public void neverRunsBackwardsAndStopsAtZeroTarget() {
        RobotConstants.Launcher.FLYWHEEL_CONTROL = FlywheelControl.PIDF;
        FlywheelController controller = new FlywheelController();
        assertEquals(0, controller.power(TARGET, 3000, 12, 0.02), 0); // far above target: coast, don't brake
        assertEquals(0, controller.power(0, 1500, 12, 0.02), 0);
    }

    @Test
    public void asymmetricPRecoversFastCompensatesVoltageAndIsContinuous() {
        RobotConstants.Launcher.FLYWHEEL_CONTROL = FlywheelControl.PIDF;
        double dip = 0.85 * TARGET;
        double pidf = run(new FlywheelController(), dip, 12.5, 0.02, 0.15);

        RobotConstants.Launcher.FLYWHEEL_CONTROL = FlywheelControl.ASYMMETRIC_P;
        double asym = run(new FlywheelController(), dip, 12.5, 0.02, 0.15);
        assertTrue("ASYMMETRIC_P " + asym + " should recover faster than PIDF " + pidf, asym > pidf);
        assertEquals(TARGET, run(new FlywheelController(), 0, 11.2, 0.02, 3), 5);
        assertEquals(TARGET, run(new FlywheelController(), 0, 13.8, 0.02, 3), 5);

        // Effective motor voltage (power * volts) for a small unsaturated error is invariant to battery voltage
        FlywheelController c = new FlywheelController();
        double target = 900;
        double pHighV = c.power(target, target - 20, 13.5, 0.02);
        double pLowV = c.power(target, target - 20, 11.0, 0.02);
        assertEquals(pHighV * 13.5, pLowV * 11.0, 1e-9);

        // Below target responds more strongly than equal error above target, with no step discontinuity at error = 0
        double ff = c.power(target, target, 12, 0.02);
        double below = c.power(target, target - 15, 12, 0.02);
        double above = c.power(target, target + 15, 12, 0.02);
        assertTrue("steeper below target", (below - ff) > (ff - above));
        assertEquals(0, c.power(target, 3000, 12, 0.02), 0); // still coast-only above target
    }
}
