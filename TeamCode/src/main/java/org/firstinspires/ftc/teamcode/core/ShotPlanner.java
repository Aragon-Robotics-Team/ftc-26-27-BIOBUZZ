package org.firstinspires.ftc.teamcode.core;

import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.HIVE_OPENING_WIDTH;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.AIM_LOOKAHEAD;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.BALL_DIAMETER;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.FLYWHEEL_OUT_OF_RANGE_VELOCITY;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.FLYWHEEL_SPEED_CAP;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.HOOD_MAX_ANGLE;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.READY_WINDOW_FRACTION;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.SCORING_MARGIN;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.SHOOT_ON_THE_MOVE;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.SHOT_TIME_BASE;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.SHOT_TIME_PER_INCH;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.TURRET_OFFSET_X;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.TURRET_OFFSET_Y;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;

/**
 * Plans a shot at a hive cell: flywheel speed, hood angle and turret aim, together.
 *
 * <p>Flywheel speed and hood angle come as a pair from the measured {@link ShotTable}, looked up by distance. No
 * physics model: the launcher puts backspin on the ball, so the exit speed and flight can't be calculated well
 * enough, and the table is simply what scored on the real robot.
 *
 * <p>Shooting on the move (SHOOT_ON_THE_MOVE): the ball keeps the turret's velocity when it leaves, so the robot
 * aims at a "virtual target", the real one moved back by how far that velocity carries the ball during its flight.
 * The turret points at it and the table is looked up at the distance to it: driving toward the hive needs a shorter
 * shot, away a longer one. Flight time is estimated as SHOT_TIME_BASE + SHOT_TIME_PER_INCH × distance (tuned on the
 * field, not calculated). Everything is planned from where the robot will be AIM_LOOKAHEAD from now.
 *
 * <p>Out of the table's range (or over FLYWHEEL_SPEED_CAP) there's no shot, and the plan holds the last speed and
 * hood that had one, so stopping to shoot doesn't wait for the flywheel to coast back down (it can't brake).
 * Not thread-safe.
 */
public class ShotPlanner {
    /** A planned shot. Angles in radians, distances in inches. */
    public static class Shot {
        /** In the table's range and under the speed cap. False: the speed and hood are a holding setting. */
        public final boolean hasShot;
        /** Flywheel ticks/sec, before the operator's nudge. */
        public final double flywheelVelocity;
        /** Hood angle (hood travel), within HOOD_MIN_ANGLE..HOOD_MAX_ANGLE. */
        public final double hoodAngle;
        /** Robot-relative turret angle. */
        public final double turretAngle;
        /** How fast turretAngle is changing as the robot moves (radians/sec), for the turret feedforward. */
        public final double turretRate;
        /** How far the turret can be off either way and still score (with READY_WINDOW_FRACTION applied). */
        public final double aimTolerance;
        /** Distance the table was looked up at: turret pivot to the virtual target. */
        public final double distance;
        /** Estimated seconds from launch to the opening. */
        public final double timeOfFlight;
        /** How far the turret aims off the real target to allow for the robot's motion. */
        public final double leadAngle;

        Shot(boolean hasShot, double flywheelVelocity, double hoodAngle, double turretAngle, double turretRate,
             double aimTolerance, double distance, double timeOfFlight, double leadAngle) {
            this.hasShot = hasShot;
            this.flywheelVelocity = flywheelVelocity;
            this.hoodAngle = hoodAngle;
            this.turretAngle = turretAngle;
            this.turretRate = turretRate;
            this.aimTolerance = aimTolerance;
            this.distance = distance;
            this.timeOfFlight = timeOfFlight;
            this.leadAngle = leadAngle;
        }
    }

    private static final int VIRTUAL_TARGET_ITERATIONS = 3;

    // The last speed and hood that had a shot, NaN before the first
    private double lastVelocity = Double.NaN;
    private double lastHood = Double.NaN;

    /**
     * @param robotVelocity field-relative (inches/sec and radians/sec), as {@code Follower.velocity()} gives it
     * @param target        center of a hive cell's opening
     */
    public Shot plan(Pose robotPose, Velocity robotVelocity, Pose target) {
        Pose pose = lookAhead(robotPose, robotVelocity);
        Pose pivot = turretPivot(pose);
        // The ball leaves with the turret pivot's velocity: robot velocity + omega × (pivot - robot center)
        double vx = 0, vy = 0;
        if (SHOOT_ON_THE_MOVE) {
            vx = robotVelocity.vx - robotVelocity.omega * (pivot.y() - pose.y());
            vy = robotVelocity.vy + robotVelocity.omega * (pivot.x() - pose.x());
        }

        // Virtual target: where the target is relative to the ball's frame. Flight time depends on the distance and
        // the distance on the flight time, so go round a few times (it settles fast: flight time changes slowly)
        double realDistance = Math.max(Math.hypot(target.x() - pivot.x(), target.y() - pivot.y()), 1);
        double aimX = target.x(), aimY = target.y();
        double distance = realDistance, time = timeOfFlight(distance);
        for (int i = 0; i < VIRTUAL_TARGET_ITERATIONS; i++) {
            aimX = target.x() - vx * time;
            aimY = target.y() - vy * time;
            distance = Math.max(Math.hypot(aimX - pivot.x(), aimY - pivot.y()), 1);
            time = timeOfFlight(distance);
        }

        double yaw = Math.atan2(aimY - pivot.y(), aimX - pivot.x());
        double directYaw = Math.atan2(target.y() - pivot.y(), target.x() - pivot.x());
        // Rate the bearing to a fixed point turns as the pivot moves, less the robot's own turning
        double turretRate = (Math.sin(yaw) * vx - Math.cos(yaw) * vy) / distance - robotVelocity.omega;
        double halfWidth = HIVE_OPENING_WIDTH / 2 - BALL_DIAMETER / 2 - SCORING_MARGIN;
        double aimTolerance = Math.atan2(Math.max(halfWidth, 0), realDistance) * READY_WINDOW_FRACTION;

        double velocity = ShotTable.velocityAt(distance);
        double hood = ShotTable.hoodAt(distance);
        boolean hasShot = ShotTable.covers(distance) && velocity <= FLYWHEEL_SPEED_CAP;
        if (hasShot) {
            lastVelocity = velocity;
            lastHood = hood;
        } else {
            velocity = Double.isNaN(lastVelocity) ? FLYWHEEL_OUT_OF_RANGE_VELOCITY : lastVelocity;
            hood = !Double.isNaN(lastHood) ? lastHood : Double.isNaN(hood) ? HOOD_MAX_ANGLE : hood;
        }

        return new Shot(hasShot, velocity, hood, Angle.normalizeSigned(yaw - pose.heading()), turretRate,
                aimTolerance, distance, time, Angle.normalizeSigned(yaw - directYaw));
    }

    /** Estimated flight time (seconds) for a shot this far (inches). */
    public static double timeOfFlight(double distance) {
        return Math.max(0, SHOT_TIME_BASE + SHOT_TIME_PER_INCH * distance);
    }

    /** Turret pivot in field coordinates. */
    public static Pose turretPivot(Pose robotPose) {
        double cos = Math.cos(robotPose.heading());
        double sin = Math.sin(robotPose.heading());
        return new Pose(
                robotPose.x() + TURRET_OFFSET_X * cos - TURRET_OFFSET_Y * sin,
                robotPose.y() + TURRET_OFFSET_X * sin + TURRET_OFFSET_Y * cos,
                robotPose.heading());
    }

    /** Aim from where the robot will be once this loop's commands take effect. */
    private static Pose lookAhead(Pose robotPose, Velocity robotVelocity) {
        return new Pose(
                robotPose.x() + robotVelocity.vx * AIM_LOOKAHEAD,
                robotPose.y() + robotVelocity.vy * AIM_LOOKAHEAD,
                robotPose.heading() + robotVelocity.omega * AIM_LOOKAHEAD);
    }
}
