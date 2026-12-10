package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.core.ShotPlanner.Shot;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;

public class ShotPlannerTest {
    private static final Pose TARGET = RobotConstants.Field.RED_HIVE_RIGHT_CELL;

    private double savedCap;
    private boolean savedOnTheMove;

    @Before
    public void setUp() {
        savedCap = RobotConstants.Launcher.FLYWHEEL_SPEED_CAP;
        savedOnTheMove = RobotConstants.Launcher.SHOOT_ON_THE_MOVE;
        RobotConstants.Launcher.FLYWHEEL_SPEED_CAP = 1e5;
        RobotConstants.Launcher.SHOOT_ON_THE_MOVE = true;
        // 40 in: 800 ticks/s with the hood at 30°; 80 in: 1000 ticks/s at 20°
        ShotTable.setForTest(Arrays.asList(
                new ShotTable.Entry(40, 800, Math.toRadians(30)),
                new ShotTable.Entry(80, 1000, Math.toRadians(20))));
    }

    @After
    public void tearDown() {
        RobotConstants.Launcher.FLYWHEEL_SPEED_CAP = savedCap;
        RobotConstants.Launcher.SHOOT_ON_THE_MOVE = savedOnTheMove;
        ShotTable.setForTest(new ArrayList<>());
    }

    /** Facing the cell from straight out in front of it (-y side), this far from the turret to the opening. */
    private static Pose spot(double distance) {
        return new Pose(TARGET.x(), TARGET.y() - distance - RobotConstants.Launcher.TURRET_OFFSET_X, Math.toRadians(90));
    }

    @Test
    public void standingShotTakesTheTablesPairAndAimsStraight() {
        Shot shot = new ShotPlanner().plan(spot(60), Velocity.zero(), TARGET);
        assertTrue(shot.hasShot);
        assertEquals(60, shot.distance, 1e-6);
        assertEquals(900, shot.flywheelVelocity, 1e-6);
        assertEquals(Math.toRadians(25), shot.hoodAngle, 1e-9);
        assertEquals(0, shot.turretAngle, 1e-9);
        assertEquals(0, shot.leadAngle, 1e-9);
        assertEquals(0, shot.turretRate, 1e-9);
        assertTrue(shot.aimTolerance > 0);
    }

    @Test
    public void drivingAtTheHiveLooksUpAShorterShot() {
        double speed = 20; // in/s, straight at the opening (+y)
        Shot shot = new ShotPlanner().plan(spot(60), new Velocity(0, speed, 0), TARGET);
        double fromLookAhead = 60 - speed * RobotConstants.Launcher.AIM_LOOKAHEAD;
        // The ball's own forward speed covers part of the way: look up the distance less that
        assertEquals(fromLookAhead - speed * shot.timeOfFlight, shot.distance, 1e-3);
        assertEquals(shot.timeOfFlight, ShotPlanner.timeOfFlight(shot.distance), 1e-3);
        assertTrue(shot.flywheelVelocity < 900);
        assertEquals("still straight at it", 0, shot.turretAngle, 1e-9);
    }

    @Test
    public void drivingAcrossLeadsTheTarget() {
        double speed = 20; // in/s, across the opening (+x)
        Shot shot = new ShotPlanner().plan(spot(60), new Velocity(speed, 0, 0), TARGET);
        // The ball drifts +x on the way, so aim at the target moved -x by the drift
        double pivotX = TARGET.x() + speed * RobotConstants.Launcher.AIM_LOOKAHEAD;
        double aimX = TARGET.x() - speed * shot.timeOfFlight;
        assertEquals(Math.hypot(aimX - pivotX, 60), shot.distance, 1e-3);
        assertEquals(Math.atan2(60, aimX - pivotX) - Math.toRadians(90), shot.turretAngle, 1e-6);
        assertTrue("leads toward -x (CCW)", shot.leadAngle > 0);
        assertTrue("the turret has to keep turning", shot.turretRate != 0);
    }

    @Test
    public void standingWithShootOnTheMoveOffIgnoresMotion() {
        RobotConstants.Launcher.SHOOT_ON_THE_MOVE = false;
        Shot shot = new ShotPlanner().plan(spot(60), new Velocity(20, 0, 0), TARGET);
        assertEquals(0, shot.leadAngle, 1e-9);
    }

    @Test
    public void outOfRangeHoldsTheLastPairThatHadAShot() {
        ShotPlanner planner = new ShotPlanner();
        Shot near = planner.plan(spot(60), Velocity.zero(), TARGET);
        Shot far = planner.plan(spot(80 + RobotConstants.Launcher.SHOT_TABLE_EXTRAPOLATE + 10), Velocity.zero(),
                TARGET);
        assertFalse(far.hasShot);
        assertEquals(near.flywheelVelocity, far.flywheelVelocity, 1e-9);
        assertEquals(near.hoodAngle, far.hoodAngle, 1e-9);
    }

    @Test
    public void overTheCapIsNoShot() {
        RobotConstants.Launcher.FLYWHEEL_SPEED_CAP = 950;
        ShotPlanner planner = new ShotPlanner();
        assertTrue(planner.plan(spot(60), Velocity.zero(), TARGET).hasShot);
        Shot far = planner.plan(spot(78), Velocity.zero(), TARGET);
        assertFalse(far.hasShot);
        assertEquals(900, far.flywheelVelocity, 1e-6);
    }

    @Test
    public void emptyTableHasNoShot() {
        ShotTable.setForTest(new ArrayList<>());
        Shot shot = new ShotPlanner().plan(spot(60), Velocity.zero(), TARGET);
        assertFalse(shot.hasShot);
        assertEquals(RobotConstants.Launcher.FLYWHEEL_OUT_OF_RANGE_VELOCITY, shot.flywheelVelocity, 1e-9);
        assertEquals(RobotConstants.Launcher.HOOD_MAX_ANGLE, shot.hoodAngle, 1e-9);
    }
}
