package org.firstinspires.ftc.teamcode.core;

import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.HIVE_OPENING_CENTER_Z;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.HIVE_OPENING_HEIGHT;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.HIVE_OPENING_TILT;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.HIVE_OPENING_WIDTH;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.*;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;

/**
 * Finds the shot into a hive cell by simulating the ball's flight: gravity, air drag and lift from backspin (none
 * while LIFT_COEFFICIENT is 0, as for our counter-rollered launcher), launched with the turret pivot's velocity (the
 * ball keeps the robot's motion; the air stays still). The hood sets the launch angle, and moves where the ball leaves
 * (it leaves where the hood ends, partway round the flywheel). Two solves:
 * <ul>
 * <li>{@link #solve}, the plan: the hood at the planned angle for the distance ({@link #planHoodAngle}), unknowns exit
 *     speed and turret heading. Newton's method puts the simulated ball through the middle of the opening, then the
 *     speed is moved to the middle of the range of speeds that still score (the most room for flywheel error). The
 *     flywheel's target speed comes from this.</li>
 * <li>{@link #solveHood}: the exit speed is given (from the flywheel's measured speed), unknowns hood angle and turret
 *     heading, then the hood angle is moved to the middle of the range that scores. This is the hood compensation:
 *     the hood follows the flywheel's real speed and the robot's motion, which the flywheel can't do quickly.</li>
 * </ul>
 * Each is solved every loop from its last answer, so it usually takes one Newton step. Not thread-safe; one per
 * Launcher.
 */
public class ShotSolver {
    /** A solved shot. Angles in radians, distances in inches, speeds in inches/sec. */
    public static class Shot {
        /** False if no exit speed within the flywheel's range (or, for a hood solve, no hood angle) gets it in from here. */
        public final boolean feasible;
        /** Ball speed out of the launcher. */
        public final double exitSpeed;
        /** Flywheel ticks/sec for exitSpeed, before the operator's nudge. */
        public final double flywheelVelocity;
        /** Launch angle above horizontal: where the hood goes. */
        public final double hoodAngle;
        /** Robot-relative turret angle. */
        public final double turretAngle;
        /** How fast turretAngle is changing as the robot moves (radians/sec), for the turret feedforward. */
        public final double turretRate;
        /** Exit speed can be off by this much either way (at this hood angle) and still score. */
        public final double speedTolerance;
        /** Hood angle can be off by this much either way (at this exit speed) and still score. */
        public final double hoodTolerance;
        /** Turret angle can be off by this much either way and still score. */
        public final double angleTolerance;
        /** Seconds from launch to the opening. */
        public final double timeOfFlight;
        /** How far the turret aims off the target to allow for the robot's motion (radians). */
        public final double leadAngle;
        /** Horizontal distance from the turret pivot to the center of the opening. */
        public final double distance;

        Shot(boolean feasible, double exitSpeed, double hoodAngle, double turretAngle, double turretRate,
             double speedTolerance, double hoodTolerance, double angleTolerance, double timeOfFlight, double leadAngle,
             double distance) {
            this.feasible = feasible;
            this.exitSpeed = exitSpeed;
            this.flywheelVelocity = Math.min(exitSpeed * FLYWHEEL_TICKS_PER_EXIT_SPEED, FLYWHEEL_MAX_VELOCITY);
            this.hoodAngle = hoodAngle;
            this.turretAngle = turretAngle;
            this.turretRate = turretRate;
            this.speedTolerance = speedTolerance;
            this.hoodTolerance = hoodTolerance;
            this.angleTolerance = angleTolerance;
            this.timeOfFlight = timeOfFlight;
            this.leadAngle = leadAngle;
            this.distance = distance;
        }
    }

    private static final double GRAVITY = 386.09;     // in/s²
    private static final double METERS_PER_INCH = 0.0254;
    private static final double STEP = 0.01;          // integration step (s); RK4, so this is plenty
    private static final double MAX_FLIGHT = 2.0;     // s
    private static final double SPEED_PROBE = 0.5;    // in/s, for the Newton derivatives
    private static final double YAW_PROBE = 0.002;    // rad
    private static final double HOOD_PROBE = 0.002;   // rad
    private static final double CONVERGED = 0.05;     // in from the middle of the opening
    private static final int MAX_ITERATIONS = 8;
    private static final int MAX_PLAN_STEPS = 3;      // steeper retries for a close shot

    // ---- The scene for the current solve, set by setUp() ----
    private double pivotX, pivotY;          // turret axis (field inches)
    private double ballVx, ballVy;          // velocity the ball inherits from the robot
    private double centerX, centerY;        // center of the opening (at HIVE_OPENING_CENTER_Z)
    private double normalX, normalY, normalZ; // opening's face normal, pointing out toward the robot
    private double upX, upY, upZ;           // along the face toward its upper lip
    private double sideX, sideY;            // along the face sideways (horizontal)
    private double k;                       // ½ρA/m, per inch

    // ---- Result of the last fly(), in fields so the loop doesn't allocate ----
    private double hitUp, hitSide, hitTime;
    private double spinX, spinY;            // backspin axis of the current flight
    private double ax, ay, az;              // accel() output

    // ---- Warm starts and the plan's per-loop cache ----
    private double lastSpeed = Double.NaN;
    private double lastYaw;
    private double lastHood = Double.NaN;   // solveHood's last hood angle and heading
    private double lastHoodYaw;
    private final double[] cacheKey = new double[9];
    private Shot cached = null;

    /** The hood angle the flywheel's speed is planned for at this distance (inches, turret to the opening). */
    public static double planHoodAngle(double distance) {
        double span = HOOD_PLAN_FAR_DISTANCE - HOOD_PLAN_NEAR_DISTANCE;
        double f = span == 0 ? 0 : (distance - HOOD_PLAN_NEAR_DISTANCE) / span;
        double angle = HOOD_PLAN_NEAR_ANGLE + f * (HOOD_PLAN_FAR_ANGLE - HOOD_PLAN_NEAR_ANGLE);
        return clampHood(angle);
    }

    public static double clampHood(double angle) {
        return Math.max(HOOD_MIN_ANGLE, Math.min(HOOD_MAX_ANGLE, angle));
    }

    /** Inches from the turret axis (along the shot) to where the ball leaves, for a launch angle. Can be negative. */
    public static double exitAhead(double hoodAngle) {
        return HOOD_AXLE_AHEAD - BALL_PATH_RADIUS * Math.sin(hoodAngle);
    }

    /** Inches above the tiles where the ball leaves, for a launch angle. */
    public static double exitHeight(double hoodAngle) {
        return HOOD_AXLE_HEIGHT + BALL_PATH_RADIUS * Math.cos(hoodAngle);
    }

    /**
     * The plan: exit speed and turret heading for a shot at a hive cell with the hood at the planned angle for the
     * distance (steeper, if that has no shot from close in).
     *
     * @param robotVelocity field-relative (inches/sec and radians/sec), as {@code Follower.velocity()} gives it
     * @param target        center of the cell's opening, with its heading pointing out of the opening
     */
    public Shot solve(Pose robotPose, Velocity robotVelocity, Pose target) {
        // The turret and flywheel commands both ask every loop; only solve once
        double[] key = {robotPose.x(), robotPose.y(), robotPose.heading(), robotVelocity.vx, robotVelocity.vy,
                robotVelocity.omega, target.x(), target.y(), target.heading()};
        if (cached != null && java.util.Arrays.equals(key, cacheKey)) return cached;
        System.arraycopy(key, 0, cacheKey, 0, key.length);
        cached = solveUncached(robotPose, robotVelocity, target);
        return cached;
    }

    private Shot solveUncached(Pose robotPose, Velocity robotVelocity, Pose target) {
        Pose pose = lookAhead(robotPose, robotVelocity);
        setUp(pose, robotVelocity, target);
        double distance = Math.max(Math.hypot(centerX - pivotX, centerY - pivotY), 1);

        double hood = planHoodAngle(distance);
        Shot shot = solveAtHood(pose, robotVelocity, hood, distance);
        // Too close for the planned angle (the ball can't get up to the opening): a few steeper tries
        for (int i = 0; i < MAX_PLAN_STEPS && !shot.feasible && distance < HOOD_PLAN_NEAR_DISTANCE; i++) {
            hood += HOOD_PLAN_STEP;
            if (hood > HOOD_MAX_ANGLE + 1e-9) break;
            lastSpeed = Double.NaN;
            Shot steeper = solveAtHood(pose, robotVelocity, hood, distance);
            if (steeper.feasible) shot = steeper;
        }
        return shot;
    }

    /** The plan at a fixed hood angle: exit speed and heading by Newton, then the speed centered in its window. */
    private Shot solveAtHood(Pose pose, Velocity robotVelocity, double hood, double distance) {
        double directYaw = Math.atan2(centerY - pivotY, centerX - pivotX);
        double speed = Double.isNaN(lastSpeed) ? firstGuess(distance, hood) : lastSpeed;
        double yaw = Double.isNaN(lastSpeed) ? directYaw : lastYaw;

        // 1. Newton: hit the middle of the opening. dUp/dSpeed and dSide/dYaw are kept for the tolerances.
        boolean converged = false;
        double upPerSpeed = 0, sidePerYaw = 0;
        for (int i = 0; i < MAX_ITERATIONS && !converged; i++) {
            if (!fly(speed, yaw, hood)) {
                speed *= 1.1; // fell short of the opening's plane: go faster
                continue;
            }
            double up = hitUp, side = hitSide;
            if (!fly(speed + SPEED_PROBE, yaw, hood)) break;
            double upDv = (hitUp - up) / SPEED_PROBE, sideDv = (hitSide - side) / SPEED_PROBE;
            if (!fly(speed, yaw + YAW_PROBE, hood)) break;
            double upDyaw = (hitUp - up) / YAW_PROBE, sideDyaw = (hitSide - side) / YAW_PROBE;
            upPerSpeed = upDv;
            sidePerYaw = sideDyaw;

            if (Math.abs(up) < CONVERGED && Math.abs(side) < CONVERGED) {
                converged = true;
                break;
            }
            double det = upDv * sideDyaw - upDyaw * sideDv;
            if (Math.abs(det) < 1e-9) break;
            double dSpeed = (sideDyaw * up - upDyaw * side) / det;
            double dYaw = (upDv * side - sideDv * up) / det;
            speed -= clamp(dSpeed, 50);
            yaw -= clamp(dYaw, 0.3);
            if (speed <= 0) break;
        }

        double maxSpeed = FLYWHEEL_MAX_VELOCITY / FLYWHEEL_TICKS_PER_EXIT_SPEED;
        if (!converged || speed > maxSpeed || upPerSpeed <= 0) {
            lastSpeed = Double.NaN; // start fresh next loop
            // Keep the turret on the target and the flywheel near a sensible speed, ready for when a shot opens up
            double guess = Double.isNaN(speed) || speed <= 0 ? firstGuess(distance, hood) : speed;
            return infeasible(Math.min(guess, maxSpeed), hood, directYaw, pose, distance, robotVelocity);
        }

        // 2. Most reliable speed: the middle of the range that scores, at this heading
        double halfHeight = halfHeight();
        double low = speedForUp(-halfHeight, speed, yaw, hood, upPerSpeed);
        double high = speedForUp(halfHeight, speed, yaw, hood, upPerSpeed);
        double best = (low + high) / 2;
        double speedTolerance = (high - low) / 2;

        // Re-center sideways at the new speed (it moves a little when the robot is moving across)
        if (fly(best, yaw, hood) && Math.abs(sidePerYaw) > 1e-6) yaw -= hitSide / sidePerYaw;
        if (!fly(best, yaw, hood) || best > maxSpeed) {
            lastSpeed = Double.NaN;
            return infeasible(Math.min(speed, maxSpeed), hood, yaw, pose, distance, robotVelocity);
        }
        double time = hitTime, up = hitUp;
        // How far the hood can be off at this speed: from dUp/dHood
        double hoodTolerance = fly(best, yaw, hood + HOOD_PROBE)
                ? toleranceFrom(halfHeight, (hitUp - up) / HOOD_PROBE) : 0;

        lastSpeed = speed; // warm start from the center-hit solution, which is what Newton solves for
        lastYaw = yaw;
        return new Shot(true, best, hood, Angle.normalizeSigned(yaw - pose.heading()),
                turretRate(yaw, distance, robotVelocity.omega), speedTolerance, hoodTolerance,
                toleranceFrom(halfWidth(), sidePerYaw), time, Angle.normalizeSigned(yaw - directYaw), distance);
    }

    /**
     * Hood compensation: the hood angle and turret heading that put a ball leaving at this speed through the middle of
     * the opening, the hood centered in the range of angles that score. Not feasible (hood angle clamped to its range)
     * when no hood angle in HOOD_MIN_ANGLE..HOOD_MAX_ANGLE gets it in at this speed.
     *
     * @param exitSpeed  ball speed out of the launcher (inches/sec), e.g. from the flywheel's measured speed
     * @param startHood  hood angle to start from when there's no last answer, e.g. the plan's
     */
    public Shot solveHood(Pose robotPose, Velocity robotVelocity, Pose target, double exitSpeed, double startHood) {
        Pose pose = lookAhead(robotPose, robotVelocity);
        setUp(pose, robotVelocity, target);
        double distance = Math.max(Math.hypot(centerX - pivotX, centerY - pivotY), 1);
        double directYaw = Math.atan2(centerY - pivotY, centerX - pivotX);
        if (!(exitSpeed > 0)) {
            lastHood = Double.NaN;
            return infeasible(0, clampHood(startHood), directYaw, pose, distance, robotVelocity);
        }

        double hood = Double.isNaN(lastHood) ? clampHood(startHood) : lastHood;
        double yaw = Double.isNaN(lastHood) ? directYaw : lastHoodYaw;

        // 1. Newton on hood angle and heading
        boolean converged = false;
        double upPerHood = 0, sidePerYaw = 0;
        for (int i = 0; i < MAX_ITERATIONS && !converged; i++) {
            if (!fly(exitSpeed, yaw, hood)) {
                hood += 0.05; // fell short of (or under) the opening: steeper
                if (hood > HOOD_MAX_ANGLE + 0.2) break;
                continue;
            }
            double up = hitUp, side = hitSide;
            if (!fly(exitSpeed, yaw, hood + HOOD_PROBE)) break;
            double upDh = (hitUp - up) / HOOD_PROBE, sideDh = (hitSide - side) / HOOD_PROBE;
            if (!fly(exitSpeed, yaw + YAW_PROBE, hood)) break;
            double upDyaw = (hitUp - up) / YAW_PROBE, sideDyaw = (hitSide - side) / YAW_PROBE;
            upPerHood = upDh;
            sidePerYaw = sideDyaw;

            if (Math.abs(up) < CONVERGED && Math.abs(side) < CONVERGED) {
                converged = true;
                break;
            }
            double det = upDh * sideDyaw - upDyaw * sideDh;
            if (Math.abs(det) < 1e-9) break;
            hood -= clamp((sideDyaw * up - upDyaw * side) / det, 0.1);
            yaw -= clamp((upDh * side - sideDh * up) / det, 0.3);
            // Let it wander a little past the range, to find out how far past it the answer is
            hood = Math.max(HOOD_MIN_ANGLE - 0.2, Math.min(HOOD_MAX_ANGLE + 0.2, hood));
        }
        // A hood angle with no effect on the height (the top of the arc) can't be steered
        if (!converged || Math.abs(upPerHood) < 1e-3) {
            lastHood = Double.NaN;
            return infeasible(exitSpeed, clampHood(hood), converged ? yaw : directYaw, pose, distance, robotVelocity);
        }

        // 2. Most reliable hood angle: the middle of the range that scores
        double halfHeight = halfHeight();
        double low = hoodForUp(-halfHeight, exitSpeed, yaw, hood, upPerHood);
        double high = hoodForUp(halfHeight, exitSpeed, yaw, hood, upPerHood);
        double best = (low + high) / 2;
        double hoodTolerance = Math.abs(high - low) / 2;

        if (fly(exitSpeed, yaw, best) && Math.abs(sidePerYaw) > 1e-6) yaw -= hitSide / sidePerYaw;
        boolean inRange = best >= HOOD_MIN_ANGLE - 1e-9 && best <= HOOD_MAX_ANGLE + 1e-9;
        if (!inRange || !fly(exitSpeed, yaw, best)) {
            lastHood = Double.NaN;
            return infeasible(exitSpeed, clampHood(best), yaw, pose, distance, robotVelocity);
        }
        double time = hitTime, up = hitUp;
        double speedTolerance = fly(exitSpeed + SPEED_PROBE, yaw, best)
                ? toleranceFrom(halfHeight, (hitUp - up) / SPEED_PROBE) : 0;

        lastHood = hood;
        lastHoodYaw = yaw;
        return new Shot(true, exitSpeed, best, Angle.normalizeSigned(yaw - pose.heading()),
                turretRate(yaw, distance, robotVelocity.omega), speedTolerance, hoodTolerance,
                toleranceFrom(halfWidth(), sidePerYaw), time, Angle.normalizeSigned(yaw - directYaw), distance);
    }

    private Shot infeasible(double speed, double hood, double yaw, Pose pose, double distance, Velocity velocity) {
        return new Shot(false, speed, hood, Angle.normalizeSigned(yaw - pose.heading()),
                turretRate(yaw, distance, velocity.omega), 0, 0, 0, 0, 0, distance);
    }

    /** Aim from where the robot will be once this loop's commands take effect. */
    private static Pose lookAhead(Pose robotPose, Velocity robotVelocity) {
        return new Pose(
                robotPose.x() + robotVelocity.vx * AIM_LOOKAHEAD,
                robotPose.y() + robotVelocity.vy * AIM_LOOKAHEAD,
                robotPose.heading() + robotVelocity.omega * AIM_LOOKAHEAD);
    }

    private static double halfHeight() {
        return HIVE_OPENING_HEIGHT / 2 - BALL_DIAMETER / 2 - SCORING_MARGIN;
    }

    private static double halfWidth() {
        return HIVE_OPENING_WIDTH / 2 - BALL_DIAMETER / 2 - SCORING_MARGIN;
    }

    private static double toleranceFrom(double half, double perUnit) {
        return Math.abs(perUnit) > 1e-6 ? half / Math.abs(perUnit) : 0;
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

    private void setUp(Pose pose, Velocity velocity, Pose target) {
        Pose pivot = turretPivot(pose);
        pivotX = pivot.x();
        pivotY = pivot.y();
        if (SHOOT_ON_THE_MOVE) {
            // Pivot velocity = robot velocity + omega × (pivot - robot center)
            ballVx = velocity.vx - velocity.omega * (pivotY - pose.y());
            ballVy = velocity.vy + velocity.omega * (pivotX - pose.x());
        } else {
            ballVx = 0;
            ballVy = 0;
        }

        centerX = target.x();
        centerY = target.y();
        double outX = Math.cos(target.heading()), outY = Math.sin(target.heading());
        double cosTilt = Math.cos(HIVE_OPENING_TILT), sinTilt = Math.sin(HIVE_OPENING_TILT);
        normalX = outX * cosTilt;
        normalY = outY * cosTilt;
        normalZ = sinTilt;
        upX = -outX * sinTilt;
        upY = -outY * sinTilt;
        upZ = cosTilt;
        sideX = -outY;
        sideY = outX;

        double radius = BALL_DIAMETER / 2 * METERS_PER_INCH;
        k = 0.5 * AIR_DENSITY * Math.PI * radius * radius / BALL_MASS * METERS_PER_INCH;
    }

    /** Vacuum speed for this hood angle to reach the opening's center from a standstill. */
    private double firstGuess(double distance, double hood) {
        double rise = HIVE_OPENING_CENTER_Z - exitHeight(hood);
        double run = distance - exitAhead(hood);
        double cos = Math.cos(hood);
        double denominator = 2 * cos * cos * (run * Math.tan(hood) - rise);
        if (denominator <= 0 || run <= 0) return FLYWHEEL_MAX_VELOCITY / FLYWHEEL_TICKS_PER_EXIT_SPEED * 0.8;
        return Math.sqrt(GRAVITY * run * run / denominator);
    }

    /** Speed at which the ball crosses the face `up` inches from its center, by secant from a nearby solution. */
    private double speedForUp(double up, double speed, double yaw, double hood, double upPerSpeed) {
        double estimate = speed + up / upPerSpeed;
        for (int i = 0; i < 3; i++) {
            if (!fly(estimate, yaw, hood)) break;
            double error = hitUp - up;
            if (Math.abs(error) < CONVERGED) break;
            estimate -= error / upPerSpeed;
        }
        return estimate;
    }

    /** Hood angle at which the ball crosses the face `up` inches from its center, by secant from a nearby solution. */
    private double hoodForUp(double up, double speed, double yaw, double hood, double upPerHood) {
        double estimate = hood + up / upPerHood;
        for (int i = 0; i < 3; i++) {
            if (!fly(speed, yaw, estimate)) break;
            double error = hitUp - up;
            if (Math.abs(error) < CONVERGED) break;
            estimate -= error / upPerHood;
        }
        return estimate;
    }

    /** Rate the turret has to turn to keep this heading on a fixed point as the pivot moves and the robot spins. */
    private double turretRate(double yaw, double distance, double omega) {
        return (Math.sin(yaw) * ballVx - Math.cos(yaw) * ballVy) / distance - omega;
    }

    /**
     * Fly a ball launched at this speed, field heading and launch angle. Returns false if it never crosses the
     * opening's plane heading inward; otherwise hitUp / hitSide say where it crossed (inches from the center) and
     * hitTime when.
     */
    private boolean fly(double speed, double yaw, double hood) {
        double cosYaw = Math.cos(yaw), sinYaw = Math.sin(yaw);
        double horizontal = speed * Math.cos(hood);
        double ahead = exitAhead(hood);
        double x = pivotX + ahead * cosYaw, y = pivotY + ahead * sinYaw, z = exitHeight(hood);
        double vx = horizontal * cosYaw + ballVx, vy = horizontal * sinYaw + ballVy, vz = speed * Math.sin(hood);
        // Backspin: horizontal axis across the barrel, so the lift starts out straight up
        spinX = sinYaw;
        spinY = -cosYaw;

        double side = planeSide(x, y, z);
        for (double t = 0; t < MAX_FLIGHT; t += STEP) {
            // RK4: position' = velocity, velocity' = accel(velocity)
            accel(vx, vy, vz);
            double k1x = ax, k1y = ay, k1z = az;
            accel(vx + k1x * STEP / 2, vy + k1y * STEP / 2, vz + k1z * STEP / 2);
            double k2x = ax, k2y = ay, k2z = az;
            accel(vx + k2x * STEP / 2, vy + k2y * STEP / 2, vz + k2z * STEP / 2);
            double k3x = ax, k3y = ay, k3z = az;
            accel(vx + k3x * STEP, vy + k3y * STEP, vz + k3z * STEP);
            double k4x = ax, k4y = ay, k4z = az;

            double nx = x + STEP * (vx + STEP / 6 * (k1x + k2x + k3x));
            double ny = y + STEP * (vy + STEP / 6 * (k1y + k2y + k3y));
            double nz = z + STEP * (vz + STEP / 6 * (k1z + k2z + k3z));
            double nvx = vx + STEP / 6 * (k1x + 2 * k2x + 2 * k3x + k4x);
            double nvy = vy + STEP / 6 * (k1y + 2 * k2y + 2 * k3y + k4y);
            double nvz = vz + STEP / 6 * (k1z + 2 * k2z + 2 * k3z + k4z);

            double nextSide = planeSide(nx, ny, nz);
            if (side > 0 && nextSide <= 0) {
                double f = side / (side - nextSide);
                double hx = x + f * (nx - x) - centerX;
                double hy = y + f * (ny - y) - centerY;
                double hz = z + f * (nz - z) - HIVE_OPENING_CENTER_Z;
                double inward = -((vx + f * (nvx - vx)) * normalX + (vy + f * (nvy - vy)) * normalY
                        + (vz + f * (nvz - vz)) * normalZ);
                if (inward <= 0) return false;
                hitUp = hx * upX + hy * upY + hz * upZ;
                hitSide = hx * sideX + hy * sideY;
                hitTime = t + f * STEP;
                return true;
            }
            if (nz < 0) return false;
            x = nx; y = ny; z = nz;
            vx = nvx; vy = nvy; vz = nvz;
            side = nextSide;
        }
        return false;
    }

    /** Distance in front of the opening's plane (positive on the robot's side). */
    private double planeSide(double x, double y, double z) {
        return (x - centerX) * normalX + (y - centerY) * normalY + (z - HIVE_OPENING_CENTER_Z) * normalZ;
    }

    /** Gravity, drag against the velocity, and lift across it from the backspin. Writes ax, ay, az. */
    private void accel(double vx, double vy, double vz) {
        double speed = Math.sqrt(vx * vx + vy * vy + vz * vz);
        double drag = k * DRAG_COEFFICIENT * speed;
        // Lift along spin × velocity, magnitude k·Cl·speed²
        double lx = spinY * vz, ly = -spinX * vz, lz = spinX * vy - spinY * vx;
        double lNorm = Math.sqrt(lx * lx + ly * ly + lz * lz);
        double lift = lNorm > 1e-9 ? k * LIFT_COEFFICIENT * speed * speed / lNorm : 0;
        ax = -drag * vx + lift * lx;
        ay = -drag * vy + lift * ly;
        az = -drag * vz + lift * lz - GRAVITY;
    }

    private static double clamp(double value, double limit) {
        return Math.max(-limit, Math.min(limit, value));
    }
}
