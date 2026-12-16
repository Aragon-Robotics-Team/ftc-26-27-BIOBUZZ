package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.core.ShotSolver.Shot;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class ShotSolverTest {
    private static final Pose TARGET = RobotConstants.Field.RED_HIVE_RIGHT_CELL; // opening faces -y

    private double savedNearAngle, savedFarAngle, savedMinAngle, savedMaxAngle, savedMaxVelocity;

    @Before
    public void save() {
        savedNearAngle = RobotConstants.Launcher.HOOD_PLAN_NEAR_ANGLE;
        savedFarAngle = RobotConstants.Launcher.HOOD_PLAN_FAR_ANGLE;
        savedMinAngle = RobotConstants.Launcher.HOOD_MIN_ANGLE;
        savedMaxAngle = RobotConstants.Launcher.HOOD_MAX_ANGLE;
        savedMaxVelocity = RobotConstants.Launcher.FLYWHEEL_MAX_VELOCITY;
        // Don't let this robot's mechanical limits decide the general solver physics tests
        RobotConstants.Launcher.HOOD_MIN_ANGLE = Math.toRadians(30);
        RobotConstants.Launcher.HOOD_MAX_ANGLE = Math.toRadians(70);
        RobotConstants.Launcher.FLYWHEEL_MAX_VELOCITY = 1e5;
    }

    @After
    public void restore() {
        RobotConstants.Launcher.HOOD_PLAN_NEAR_ANGLE = savedNearAngle;
        RobotConstants.Launcher.HOOD_PLAN_FAR_ANGLE = savedFarAngle;
        RobotConstants.Launcher.HOOD_MIN_ANGLE = savedMinAngle;
        RobotConstants.Launcher.HOOD_MAX_ANGLE = savedMaxAngle;
        RobotConstants.Launcher.FLYWHEEL_MAX_VELOCITY = savedMaxVelocity;
    }

    /** Facing the cell from straight out in front of it, this far from the turret to the opening. */
    private static Pose spot(double distance) {
        return new Pose(TARGET.x(), TARGET.y() - distance - RobotConstants.Launcher.TURRET_OFFSET_X, Math.toRadians(90));
    }

    @Test
    public void planUsesThePlannedHoodAngle() {
        for (double distance : new double[] {48, 72, 96, 120}) {
            Shot plan = new ShotSolver().solve(spot(distance), Velocity.zero(), TARGET);
            assertTrue("no plan at " + distance, plan.feasible);
            assertEquals(ShotSolver.planHoodAngle(plan.distance), plan.hoodAngle, 1e-9);
            assertEquals("straight at it", 0, plan.turretAngle, 1e-3);
            assertTrue(plan.speedTolerance > 0 && plan.hoodTolerance > 0);
        }
    }

    @Test
    public void hoodAtThePlannedSpeedStaysNearThePlannedAngle() {
        for (double distance : new double[] {48, 72, 96}) {
            ShotSolver solver = new ShotSolver();
            Shot plan = solver.solve(spot(distance), Velocity.zero(), TARGET);
            Shot hood = solver.solveHood(spot(distance), Velocity.zero(), TARGET, plan.exitSpeed, plan.hoodAngle);
            assertTrue("no hood shot at " + distance, hood.feasible);
            // Both are centered in their windows, so they nearly agree
            assertEquals("at " + distance, plan.hoodAngle, hood.hoodAngle, plan.hoodTolerance);
        }
    }

    @Test
    public void slowerFlywheelRaisesTheHoodAndTheHoodShotIsConsistent() {
        double distance = 72;
        ShotSolver solver = new ShotSolver();
        Shot plan = solver.solve(spot(distance), Velocity.zero(), TARGET);
        double slower = plan.exitSpeed * 0.95; // the flywheel just lost 5% to a ball
        Shot hood = solver.solveHood(spot(distance), Velocity.zero(), TARGET, slower, plan.hoodAngle);
        assertTrue(hood.feasible);
        assertNotEquals(plan.hoodAngle, hood.hoodAngle, Math.toRadians(0.5));
        assertTrue("hood tolerance " + hood.hoodTolerance, hood.hoodTolerance > 0);

        // Cross-check against the plan solver: with the hood fixed where solveHood put it, the plan's speed comes
        // back close to the slower speed
        RobotConstants.Launcher.HOOD_PLAN_NEAR_ANGLE = hood.hoodAngle;
        RobotConstants.Launcher.HOOD_PLAN_FAR_ANGLE = hood.hoodAngle;
        Shot check = new ShotSolver().solve(spot(distance), Velocity.zero(), TARGET);
        assertTrue(check.feasible);
        assertEquals(slower, check.exitSpeed, check.speedTolerance * 0.5);
    }

    @Test
    public void hoodMakesUpForDrivingAtTheHive() {
        double distance = 84;
        ShotSolver solver = new ShotSolver();
        Shot standing = solver.solve(spot(distance), Velocity.zero(), TARGET);
        // Driving straight at the opening (+y) at 30 in/s, flywheel still at the standing speed
        Velocity driving = new Velocity(0, 30, 0);
        Shot moving = solver.solveHood(spot(distance), driving, TARGET, standing.exitSpeed, standing.hoodAngle);
        assertTrue(moving.feasible);
        assertNotEquals(standing.hoodAngle, moving.hoodAngle, Math.toRadians(0.5));
        assertEquals("still straight at it", 0, moving.turretAngle, 1e-3);
    }

    @Test
    public void noHoodAngleForAFarTooSlowBall() {
        double distance = 96;
        ShotSolver solver = new ShotSolver();
        Shot plan = solver.solve(spot(distance), Velocity.zero(), TARGET);
        Shot hood = solver.solveHood(spot(distance), Velocity.zero(), TARGET, plan.exitSpeed * 0.5, plan.hoodAngle);
        assertFalse(hood.feasible);
        assertTrue(hood.hoodAngle >= RobotConstants.Launcher.HOOD_MIN_ANGLE
                && hood.hoodAngle <= RobotConstants.Launcher.HOOD_MAX_ANGLE);
        Shot stopped = solver.solveHood(spot(distance), Velocity.zero(), TARGET, 0, plan.hoodAngle);
        assertFalse(stopped.feasible);
    }

    @Test
    public void planHoodAngleIsSteepCloseAndFlatFar() {
        assertTrue(ShotSolver.planHoodAngle(36) > ShotSolver.planHoodAngle(120));
        assertEquals(RobotConstants.Launcher.HOOD_MAX_ANGLE, ShotSolver.planHoodAngle(0), 1e-9);
        assertEquals(RobotConstants.Launcher.HOOD_MIN_ANGLE, ShotSolver.planHoodAngle(500), 1e-9);
    }
}
