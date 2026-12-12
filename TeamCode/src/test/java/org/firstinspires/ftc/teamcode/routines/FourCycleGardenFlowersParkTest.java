package org.firstinspires.ftc.teamcode.routines;

import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.RED_HIVE_RIGHT_CELL;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.FLOWERS;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.HIVE_FEET;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.ROBOT_LENGTH;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.ROBOT_WIDTH;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.FLYWHEEL_SPEED_CAP;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.TURRET_MAX_ANGLE;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.TURRET_MIN_ANGLE;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.ShotSolver;
import org.junit.Test;

/**
 * Four (and Three) Cycle use the shared FieldPoses; the flower-side and RIGHT launch spots are checked in
 * FlowerLaunchShotTest. This covers the preload shot and the routine's own alliance-wall corridor.
 */
public class FourCycleGardenFlowersParkTest {
    private final FieldPoses poses = new FieldPoses(PoseFactory.degrees());

    @Test
    public void startLaunchReachesRightCell() {
        Pose robot = poses.startLaunch;
        double turret = Angle.normalizeSigned(
                Math.atan2(RED_HIVE_RIGHT_CELL.y() - robot.y(), RED_HIVE_RIGHT_CELL.x() - robot.x()) - robot.heading());
        double margin = Math.toRadians(10);
        assertTrue("startLaunch -> RIGHT turret=" + Math.toDegrees(turret) + " deg too close to a limit",
                turret >= TURRET_MIN_ANGLE + margin && turret <= TURRET_MAX_ANGLE - margin);

        ShotSolver.Shot shot = new ShotSolver().solve(robot, Velocity.zero(), RED_HIVE_RIGHT_CELL);
        assertTrue("startLaunch -> RIGHT should have a feasible shot", shot.feasible);
        assertTrue("startLaunch -> RIGHT flywheelVelocity=" + shot.flywheelVelocity + " exceeds cap " + FLYWHEEL_SPEED_CAP,
                shot.flywheelVelocity <= FLYWHEEL_SPEED_CAP);
    }

    @Test
    public void leftCorridorClearsLoadingZoneFlowerAndHiveFoot() {
        double leftEdge = FourCycleGardenFlowersPark.CORRIDOR_X - ROBOT_WIDTH / 2;
        double rightEdge = FourCycleGardenFlowersPark.CORRIDOR_X + ROBOT_WIDTH / 2;
        assertTrue("clears left flower (x <= 7.6)", leftEdge > 7.6 + 6.0);
        assertTrue("clears loading zone (x <= 12.9)", leftEdge > 12.9 + 6.0);
        assertTrue("clears hive foot bar (x >= 47.25)", rightEdge < 47.25 - 6.0);
    }

    // Half the robot's diagonal: how far a corner reaches from the center while it turns
    private static final double TURN_SWEEP = Math.hypot(ROBOT_LENGTH / 2, ROBOT_WIDTH / 2);

    @Test
    public void crossingUnderTheHiveIsSidewaysAndTurnsOnlyOutsideIt() {
        // Dec 12: turning under the hive hit its mounts. Same sideways heading from flowerLaunch to underHiveAudienceEnd
        assertEquals(poses.flowerLaunch.heading(), poses.underHiveAudienceEnd.heading(), 1e-9);
        assertEquals(poses.flowerLaunch.x(), poses.underHiveAudienceEnd.x(), 1e-9);
        // The turn (underHiveAudienceEnd <-> gardenCenterLine) stays clear of the feet's audience ends, sweep and all
        double feetStart = Math.min(HIVE_FEET[0][1], HIVE_FEET[1][1]);
        double turnTop = Math.max(poses.underHiveAudienceEnd.y(), poses.gardenCenterLine.y()) + TURN_SWEEP;
        assertTrue("turn reaches y=" + turnTop + ", feet start at " + feetStart, turnTop < feetStart - 1.0);
        // The sideways robot goes between the feet
        double half = ROBOT_LENGTH / 2;
        assertTrue(poses.flowerLaunch.x() - half > HIVE_FEET[0][2] + 2.0);
        assertTrue(poses.flowerLaunch.x() + half < HIVE_FEET[1][0] - 2.0);
    }

    @Test
    public void rightLaunchToLeftFlowerClearsTheHiveFoot() {
        // Too late to cross back: rightLaunch -> corridor low end (turning) -> the close flower's approach (not turning)
        double footY = HIVE_FEET[0][1], footX = HIVE_FEET[0][0];
        double corridorY = FourCycleGardenFlowersPark.CORRIDOR_LOW_Y, corridorX = FourCycleGardenFlowersPark.CORRIDOR_X;
        Pose approach = poses.redLeftFlowerApproach;
        assertTrue("the turn stays short of the foot's end",
                Math.max(poses.rightLaunch.y(), corridorY) + TURN_SWEEP < footY - 1.0);
        // Then at the approach's heading (180: length along x) from the corridor to the approach, left of the foot
        assertEquals(Math.PI, approach.heading(), 1e-9);
        assertTrue(Math.max(corridorX, approach.x()) + ROBOT_LENGTH / 2 < footX - 4.0);
        // and clear of the close flower's base (x <= 7.6)
        assertTrue(Math.min(corridorX, approach.x()) - ROBOT_LENGTH / 2 > 7.6 + 4.0);
    }

    // The lowered matchloader wedge's tip, ahead of the robot's center (Dec 10: 5 in past the front bumper)
    private static final double WEDGE_REACH = ROBOT_LENGTH / 2 + 5.0;

    @Test
    public void flowerSpotsAreSquareOnTheFlowerColumns() {
        Pose leftColumn = FLOWERS[2], rearColumn = FLOWERS[0];
        // Close flower: the old spots were ~22 in off in y (Dec 12); Out and In are on the column
        assertEquals(leftColumn.y(), poses.redLeftFlowerOut.y(), 1.0);
        assertEquals(leftColumn.y(), poses.redLeftFlowerIn.y(), 1.0);
        // Far flower: on the column, give or take the Dec 12 shift to the right
        assertEquals(rearColumn.x(), poses.redFarFlowerOut.x(), 2.5);
        assertEquals(poses.redFarFlowerOut.x(), poses.redFarFlowerIn.x(), 1e-9);
    }

    @Test
    public void loweredWedgeClearsTheFlowerBaseAtOut() {
        // Flower bases (tools/path-planner field.ts): red wall x <= 7.6, rear wall y >= 136.4
        double leftTip = poses.redLeftFlowerOut.x() - WEDGE_REACH;
        double rearTip = poses.redFarFlowerOut.y() + WEDGE_REACH;
        assertTrue("close flower wedge tip x=" + leftTip, leftTip > 7.6 + 0.5);
        assertTrue("far flower wedge tip y=" + rearTip, rearTip < 136.4 - 0.5);
    }

    @Test
    public void allianceApplyIsSelfInverseForParkRouting() {
        Pose red = poses.topPark;
        Pose roundTrip = Alliance.BLUE.apply(Alliance.BLUE.apply(red));
        assertEquals(red.x(), roundTrip.x(), 1e-9);
        assertEquals(red.y(), roundTrip.y(), 1e-9);
        assertEquals(0, Angle.normalizeSigned(red.heading() - roundTrip.heading()), 1e-9);
    }
}
