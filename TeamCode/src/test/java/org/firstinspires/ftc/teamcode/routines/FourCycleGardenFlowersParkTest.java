package org.firstinspires.ftc.teamcode.routines;

import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.CENTER_LINE;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.RED_HIVE_LEFT_CELL;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.RED_HIVE_RIGHT_CELL;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.ROBOT_LENGTH;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.ROBOT_WIDTH;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.WALL;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.FLYWHEEL_SPEED_CAP;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.TURRET_MAX_ANGLE;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.TURRET_MIN_ANGLE;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.ShotSolver;
import org.junit.Test;

public class FourCycleGardenFlowersParkTest {
    @Test
    public void startPoseSatisfiesG304AndAlignsWithSeam() {
        double x = FourCycleGardenFlowersPark.startX();
        double y = FourCycleGardenFlowersPark.startY();

        // Flush against the audience wall sideways (heading 180°), front bumper on B1/C1 seam (x = 48.0)
        assertEquals(WALL, y - ROBOT_WIDTH / 2, 1e-9);
        assertEquals(48.0, x - ROBOT_LENGTH / 2, 1e-9);
        assertTrue("rear bumper must stay on Red side (G304.A)", x + ROBOT_LENGTH / 2 < CENTER_LINE);
    }

    @Test
    public void allShootingSpotsAreInsideTurretLimits() {
        assertTurretInRange("start -> RIGHT",
                new Pose(FourCycleGardenFlowersPark.startX(), FourCycleGardenFlowersPark.startY(), Math.toRadians(180)),
                RED_HIVE_RIGHT_CELL, 10);
        // Only 3°: it needs -166.5°, and the right soft limit came in to -170° (Dec 11) to keep the turret Axons off
        // their hard stop. The team chose that over re-pathing this shot; turn the robot here if it needs more room
        assertTurretInRange("rearFlowerShoot -> LEFT",
                new Pose(FourCycleGardenFlowersPark.REAR_FLOWER_X, FourCycleGardenFlowersPark.rearFlowerShootY(), Math.toRadians(90)),
                RED_HIVE_LEFT_CELL, 3);
        assertTurretInRange("audienceLaunch -> RIGHT",
                new Pose(FourCycleGardenFlowersPark.AUDIENCE_LAUNCH_X, FourCycleGardenFlowersPark.AUDIENCE_LAUNCH_Y, Math.toRadians(90)),
                RED_HIVE_RIGHT_CELL, 10);
    }

    @Test
    public void allShootingSpotsProduceFeasibleShotsWithinSpeedCap() {
        assertFeasibleShot("start -> RIGHT",
                new Pose(FourCycleGardenFlowersPark.startX(), FourCycleGardenFlowersPark.startY(), Math.toRadians(180)),
                RED_HIVE_RIGHT_CELL);
        assertFeasibleShot("rearFlowerShoot -> LEFT",
                new Pose(FourCycleGardenFlowersPark.REAR_FLOWER_X, FourCycleGardenFlowersPark.rearFlowerShootY(), Math.toRadians(90)),
                RED_HIVE_LEFT_CELL);
        assertFeasibleShot("audienceLaunch -> RIGHT",
                new Pose(FourCycleGardenFlowersPark.AUDIENCE_LAUNCH_X, FourCycleGardenFlowersPark.AUDIENCE_LAUNCH_Y, Math.toRadians(90)),
                RED_HIVE_RIGHT_CELL);
    }

    private static void assertFeasibleShot(String label, Pose robot, Pose target) {
        ShotSolver solver = new ShotSolver();
        ShotSolver.Shot shot = solver.solve(robot, Velocity.zero(), target);
        assertTrue(label + " should have a feasible shot", shot.feasible);
        assertTrue(label + " flywheelVelocity=" + shot.flywheelVelocity + " exceeds cap " + FLYWHEEL_SPEED_CAP,
                shot.flywheelVelocity <= FLYWHEEL_SPEED_CAP);
        ShotSolver.Shot hood = solver.solveHood(robot, Velocity.zero(), target, shot.exitSpeed, shot.hoodAngle);
        assertTrue(label + " hood compensation should be feasible within 55-75 deg", hood.feasible);
    }

    @Test
    public void matchloaderClearsFlowersBeforeDropAndReachesUnderWhenIn() {
        double reach = FourCycleGardenFlowersPark.matchloaderReach();
        assertEquals(13.25, reach, 1e-9);

        // Rear flower: front face y = 136.4, center y = 139.25, rear wall y = 142.75
        double rearDropTip = FourCycleGardenFlowersPark.rearFlowerShootY() + reach;
        double rearInTip = FourCycleGardenFlowersPark.rearFlowerInY() + reach;
        assertTrue("rear wedge clears flower when lowering", rearDropTip < FourCycleGardenFlowersPark.REAR_FLOWER_FRONT_Y - 1.0);
        assertTrue("rear wedge reaches past flower center", rearInTip > 139.25);
        assertTrue("rear wedge stays inside rear wall", rearInTip < 144 - WALL);

        // Left flower: front face x = 7.6, center x = 4.75, red wall x = 1.25
        double leftDropTip = FourCycleGardenFlowersPark.leftFlowerApproachX() - reach;
        double leftInTip = FourCycleGardenFlowersPark.leftFlowerInX() - reach;
        assertTrue("left wedge clears flower when lowering", leftDropTip > FourCycleGardenFlowersPark.LEFT_FLOWER_FRONT_X + 1.0);
        assertTrue("left wedge reaches past flower center", leftInTip < 4.75);
        assertTrue("left wedge stays inside red wall", leftInTip > WALL);
    }

    @Test
    public void leftCorridorClearsLoadingZoneFlowerAndHiveFoot() {
        double leftEdge = FourCycleGardenFlowersPark.CORRIDOR_X - ROBOT_WIDTH / 2;
        double rightEdge = FourCycleGardenFlowersPark.CORRIDOR_X + ROBOT_WIDTH / 2;
        assertTrue("clears left flower (x <= 7.6)", leftEdge > 7.6 + 6.0);
        assertTrue("clears loading zone (x <= 12.9)", leftEdge > 12.9 + 6.0);
        assertTrue("clears hive foot bar (x >= 47.25)", rightEdge < 47.25 - 6.0);
    }

    @Test
    public void parkSpotsOverlapLoadingZoneAndClearWall() {
        double x = FourCycleGardenFlowersPark.parkX();
        assertTrue("rear bumper clears red wall", x - ROBOT_LENGTH / 2 > WALL);
        assertTrue("x overlaps loading zone (1.4..12.9)", x - ROBOT_LENGTH / 2 < 12.9);

        // Loading zone y = 95.9..118.6
        assertTrue("bottomPark overlaps loading zone", FourCycleGardenFlowersPark.PARK_BOTTOM_Y + ROBOT_WIDTH / 2 > 95.9);
        assertTrue("topPark overlaps loading zone", FourCycleGardenFlowersPark.PARK_TOP_Y - ROBOT_WIDTH / 2 < 118.6);
    }

    @Test
    public void allianceApplyIsSelfInverseForParkRouting() {
        Pose red = new Pose(FourCycleGardenFlowersPark.AUDIENCE_LAUNCH_X, FourCycleGardenFlowersPark.AUDIENCE_LAUNCH_Y, Math.toRadians(90));
        Pose blue = Alliance.BLUE.apply(red);
        Pose roundTrip = Alliance.BLUE.apply(blue);
        assertEquals(red.x(), roundTrip.x(), 1e-9);
        assertEquals(red.y(), roundTrip.y(), 1e-9);
        assertEquals(0, Angle.normalizeSigned(red.heading() - roundTrip.heading()), 1e-9);
    }

    private static void assertTurretInRange(String label, Pose robot, Pose target, double minMarginDeg) {
        double fieldAngle = Math.atan2(target.y() - robot.y(), target.x() - robot.x());
        double turret = Angle.normalizeSigned(fieldAngle - robot.heading());
        double margin = Math.toRadians(minMarginDeg);
        assertTrue(label + " turret=" + Math.toDegrees(turret) + " deg outside limits",
                turret >= TURRET_MIN_ANGLE + margin && turret <= TURRET_MAX_ANGLE - margin);
    }
}
