package org.firstinspires.ftc.teamcode.routines;

import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.RED_HIVE_LEFT_CELL;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.RED_HIVE_RIGHT_CELL;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.FLYWHEEL_SPEED_CAP;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.TURRET_MAX_ANGLE;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.TURRET_MIN_ANGLE;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.core.ShotSolver;
import org.junit.Test;

/**
 * Where One Cycle Garden Park With Flowers and Two Cycle Garden Park Knockout shoot from. The flower-side launch spot
 * (FieldPoses.flowerLaunchHeading) reaches the LEFT (rear) cell but not the RIGHT one: its opening faces the audience
 * wall, so Knockout goes to rightLaunch for it.
 */
public class FlowerLaunchShotTest {
    private final FieldPoses poses = new FieldPoses(PoseFactory.degrees());

    @Test
    public void flowerLaunchReachesLeftCell() {
        assertTurretInRange("flowerLaunchHeading -> LEFT", poses.flowerLaunchHeading, RED_HIVE_LEFT_CELL);
        assertFeasible("flowerLaunchHeading -> LEFT", poses.flowerLaunchHeading, RED_HIVE_LEFT_CELL);
    }

    @Test
    public void flowerLaunchCantReachRightCell() {
        // If this starts passing, Knockout could shoot the RIGHT cell from the flower side instead of driving back
        assertFalse(new ShotSolver().solve(poses.flowerLaunchHeading, Velocity.zero(), RED_HIVE_RIGHT_CELL).feasible);
    }

    @Test
    public void rightLaunchReachesRightCell() {
        assertTurretInRange("rightLaunch -> RIGHT", poses.rightLaunch, RED_HIVE_RIGHT_CELL);
        assertFeasible("rightLaunch -> RIGHT", poses.rightLaunch, RED_HIVE_RIGHT_CELL);
    }

    private static void assertTurretInRange(String label, Pose robot, Pose cell) {
        double turret = Angle.normalizeSigned(Math.atan2(cell.y() - robot.y(), cell.x() - robot.x()) - robot.heading());
        double margin = Math.toRadians(10);
        assertTrue(label + " turret=" + Math.toDegrees(turret) + " deg too close to a limit",
                turret >= TURRET_MIN_ANGLE + margin && turret <= TURRET_MAX_ANGLE - margin);
    }

    private static void assertFeasible(String label, Pose robot, Pose cell) {
        ShotSolver.Shot shot = new ShotSolver().solve(robot, Velocity.zero(), cell);
        assertTrue(label + " should have a feasible shot", shot.feasible);
        assertTrue(label + " flywheelVelocity=" + shot.flywheelVelocity + " exceeds cap " + FLYWHEEL_SPEED_CAP,
                shot.flywheelVelocity <= FLYWHEEL_SPEED_CAP);
    }
}
