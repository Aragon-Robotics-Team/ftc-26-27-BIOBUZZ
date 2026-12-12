package org.firstinspires.ftc.teamcode.routines;

import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.RED_HIVE_RIGHT_CELL;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.FLOWERS;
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
