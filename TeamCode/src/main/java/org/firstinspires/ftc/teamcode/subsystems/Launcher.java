package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.*;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.ServoConfigurationType;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.core.MatchState;
import org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.TurretMode;
import org.firstinspires.ftc.teamcode.core.ShotSolver;
import org.firstinspires.ftc.teamcode.core.ShotSolver.Shot;
import org.firstinspires.ftc.teamcode.core.ShotTable;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Turreted flywheel shooter with a moving hood. The flywheel holds its speed with our own loop
 * ({@link FlywheelController}, PIDF or bang-bang, see FLYWHEEL_CONTROL), not the hub's. The turret is two Axon servos
 * on one pinion (1:1 to the turret), with an analog absolute encoder for its angle ({@link TurretEncoder} counts its
 * wraps). TURRET_MODE says how they're driven: POSITION (Axons in servo mode, each sent the target angle as a position,
 * {@link TurretServoMap}; the encoder only reports where the turret got to), or CR_PID (Axons in CR mode, a PID loop
 * on the encoder angle plus a velocity feedforward so it can track a target while the robot moves).
 * The hood is a positional servo; the code estimates where it has got to from HOOD_SPEED.
 * <p>
 * Aiming simulates every shot ({@link ShotSolver}). The flywheel's target speed is the plan: the speed for a shot with
 * the hood at the planned angle for the distance (from the measured {@link ShotTable} instead, when it has entries and
 * USE_SHOT_TABLE is on; the hood too, when the table's entries have one). The flywheel allows for at most FLYWHEEL_MOVE_LIMIT of the robot's speed: it can't brake, so
 * it shouldn't spin up for a fast drive that ends in a standing shot. With HOOD_COMPENSATION the hood and turret are
 * then solved every loop from the flywheel's measured speed and the robot's full motion, so the hood makes up for the
 * flywheel dropping after a ball and for driving toward or away from the hive. Without it (or with the shot table)
 * the hood holds the planned angle and the turret follows the plan.
 * "Ready" means the turret and hood are within the error the shot can take, and the ball's speed is right: with hood
 * compensation, some hood angle in range gets it in at the flywheel's measured speed; without, the flywheel is at
 * its target.
 * Flywheel commands require the flywheel motor, and aiming requires the turret and hood, so aiming and spinning up can
 * run at the same time. The gate and intake do the actual feeding (see Robot).
 */
public class Launcher implements Subsystem {
    /** What the launcher is waiting on. The LED shows this. */
    public enum Status {
        OFF,         // flywheel off
        NO_SHOT,     // no flywheel speed reaches the target from here
        SPINNING_UP, // flywheel not at speed yet (or, with hood compensation, too far off for the hood to make up)
        AIMING,      // ball speed fine, turret or hood not on target yet
        READY
    }

    private final DcMotorEx flywheel;
    // Read once: the servos are set up for one mode or the other
    private final boolean positionMode = TURRET_MODE == TurretMode.POSITION;
    private final CRServo turretLeft, turretRight;            // CR_PID mode, else null
    private final ServoImplEx turretLeftPos, turretRightPos;  // POSITION mode, else null
    private final Object turretLock = new Object();           // what turret commands require, in either mode
    private final AnalogInput turretEncoderInput;
    private final Servo hood;
    private final VoltageSensor battery;

    private double targetVelocity = 0;
    private double flywheelVelocity = 0;
    private double flywheelPower = 0;
    private final FlywheelController flywheelController = new FlywheelController();
    private final FlywheelVelocityObserver velocityObserver = new FlywheelVelocityObserver();
    private final ElapsedTime flywheelTimer = new ElapsedTime();
    // Battery voltage for the flywheel feedforward. Read a few times a second: it's a separate hub read, not bulk
    private double batteryVolts = 12;
    private final ElapsedTime batteryTimer = new ElapsedTime();

    // ---- Turret ----
    private final TurretEncoder turretEncoder =
            new TurretEncoder(TURRET_ENCODER_RATIO, Math.toRadians(TURRET_ENCODER_ZERO));
    private double encoderVolts = 0;
    private double turretTargetAngle = 0;
    private double turretTargetRate = 0; // rad/s the target is moving at, for the feedforward
    private boolean turretTargetClipped = false; // the wanted angle is past a soft limit
    private double turretWantedAngle = 0; // where the shot wants the turret, before clipping to the soft limits
    private double turretAngle = 0;
    private double turretPower = 0;
    private double turretServoPosition = Double.NaN; // POSITION mode: the left servo's position last sent
    private double turretRightSent = Double.NaN;      // ...and the right one's (with its trim)
    private boolean turretRightLimp = false;          // the right servo's signal is off (TURRET_RIGHT_SERVO_ENABLED false)
    private double turretCommanded = 0;               // POSITION mode: the angle the servos were last sent
    private final ElapsedTime turretHeld = new ElapsedTime(); // since turretCommanded last moved more than a little
    private int turretRewraps = 0;
    private boolean turretRewrapEnabled = true;

    // ---- Hood ----
    private double hoodTarget = (HOOD_MIN_ANGLE + HOOD_MAX_ANGLE) / 2; // launch angle commanded
    private double hoodEstimate = hoodTarget; // where the servo has probably got to, from HOOD_SPEED
    private double hoodPositionSent = Double.NaN;
    private final ElapsedTime hoodTimer = new ElapsedTime();
    // A hood angle set by hand (Shot Table Calibration), held whatever the shot says; NaN when not
    private double hoodOverride = Double.NaN;
    // The hood came from the shot table on aimAt()'s last loop
    private boolean hoodFromTable = false;

    // Operator corrections for drift in the velocity table or localization. New every OpMode, so they reset each match.
    private double velocityNudge = 0;
    private double turretNudge = 0;
    private double hoodNudge = 0; // added to aimAt()'s hood, except a hand-set override
    // Unjam held: the flywheel runs backward at UNJAM_FLYWHEEL_POWER, open loop. The target speed is kept, so the
    // flywheel goes back to it on release
    private boolean unjamming = false;

    private final ElapsedTime turretTimer = new ElapsedTime();
    private double turretIntegral = 0;
    private double lastTurretError = 0;
    private double lastTurretAngle = 0;
    private double turretVelocity = 0; // rad/s, measured

    private final ShotSolver shotSolver = new ShotSolver();
    // The flywheel's own solver while the robot is faster than FLYWHEEL_MOVE_LIMIT (a different shot from the turret's)
    private final ShotSolver limitedSolver = new ShotSolver();
    // The shots the flywheel and turret plan, while enableFlywheel() / aimAt() run
    private Shot flywheelShot = null;
    private Shot turretShot = null;
    // The hood compensation's shot (from the measured flywheel speed), while aimAt() runs with it on
    private Shot hoodShot = null;
    // While enableFlywheel() runs with the shot table: the distance it looked up and the speed it gave (before nudge)
    private boolean usingTable = false;
    private double tableDistance = 0;
    private double tableVelocity = 0;
    // The shot needs more than FLYWHEEL_SPEED_CAP: there's no shot, and the flywheel holds lastInRange instead
    private boolean overCap = false;
    // The last flywheel speed (before the nudge) for a shot within the cap, NaN before the first
    private double lastInRange = Double.NaN;
    // Manual shot (TeleOp gamepad 2 triangle): MANUAL_FLYWHEEL_SPEED and MANUAL_HOOD_FROM_VERTICAL_DEG for every shot
    private boolean manual = false;
    // Auto's manual shot: the AUTO_CLOSE_* / AUTO_FAR_* preset by launch zone instead (the robot's half of the field)
    private boolean manualByZone = false;
    private boolean inFarZone = false; // from the last pose enableFlywheel() / aimAt() saw

    public Launcher(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_MOTOR_NAME);
        flywheel.setDirection(FLYWHEEL_DIRECTION);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down, don't brake the flywheel
        // FlywheelController sets the power; the encoder still counts, so getVelocity() works
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        battery = hardwareMap.voltageSensor.iterator().next();

        if (positionMode) {
            turretLeft = turretRight = null;
            turretLeftPos = positionServo(hardwareMap, TURRET_LEFT_SERVO_NAME, TURRET_LEFT_DIRECTION);
            turretRightPos = positionServo(hardwareMap, TURRET_RIGHT_SERVO_NAME, TURRET_RIGHT_DIRECTION);
        } else {
            turretLeftPos = turretRightPos = null;
            turretLeft = crServo(hardwareMap, TURRET_LEFT_SERVO_NAME, TURRET_LEFT_DIRECTION);
            turretRight = crServo(hardwareMap, TURRET_RIGHT_SERVO_NAME, TURRET_RIGHT_DIRECTION);
        }
        // Nothing is sent to the turret servos until start(): unpowered in INIT, so it can be turned by hand
        turretEncoderInput = hardwareMap.get(AnalogInput.class, TURRET_ENCODER_NAME);
        // The encoder is absolute within a wrap: assume the turret starts within ±60° of forward, unless the OpMode
        // says otherwise with setCurrentTurretAngle() (e.g. TeleOp after Auto)
        turretEncoder.resetNear(0);
        turretAngle = readTurretAngle();
        lastTurretAngle = turretAngle;

        hood = hardwareMap.get(Servo.class, HOOD_SERVO_NAME);
    }

    // ---- Turret servos, whichever way the Driver Station configures them ----

    /** The hub's servo controller and port for a configured servo, whether set up as a CR servo or a servo. */
    private static ServoControllerEx controllerOf(HardwareMap hardwareMap, String name, int[] port) {
        CRServo cr = hardwareMap.tryGet(CRServo.class, name);
        if (cr != null) {
            port[0] = cr.getPortNumber();
            return (ServoControllerEx) cr.getController();
        }
        Servo servo = hardwareMap.get(Servo.class, name);
        port[0] = servo.getPortNumber();
        return (ServoControllerEx) servo.getController();
    }

    /** A turret servo as a positional servo (POSITION mode), on the Axon's full pulse range. */
    private static ServoImplEx positionServo(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction) {
        int[] port = new int[1];
        ServoControllerEx controller = controllerOf(hardwareMap, name, port);
        ServoImplEx servo = new ServoImplEx(controller, port[0],
                direction == DcMotorSimple.Direction.REVERSE ? Servo.Direction.REVERSE : Servo.Direction.FORWARD,
                ServoConfigurationType.getStandardServoType());
        servo.setPwmRange(new PwmControl.PwmRange(TURRET_SERVO_PWM_LOW_US, TURRET_SERVO_PWM_HIGH_US));
        return servo;
    }

    /** A turret servo as a CR servo (CR_PID mode). */
    private static CRServo crServo(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction) {
        CRServo cr = hardwareMap.tryGet(CRServo.class, name);
        if (cr == null) {
            int[] port = new int[1];
            ServoControllerEx controller = controllerOf(hardwareMap, name, port);
            cr = new CRServoImplEx(controller, port[0], ServoConfigurationType.getStandardServoType());
        }
        cr.setDirection(direction);
        return cr;
    }

    // ---- Flywheel commands ----

    /**
     * Keep the flywheel at the speed the simulated shot at the target needs, plus the operator's nudge.
     * Runs until {@link #idle()}.
     *
     * @param target center of a hive cell's opening, heading pointing out of it
     */
    public Command enableFlywheel(Supplier<Pose> robotPose, Supplier<Velocity> robotVelocity, Supplier<Pose> target) {
        return infinite(() -> {
            Pose pose = robotPose.get();
            Velocity actual = robotVelocity.get();
            Velocity velocity = limitForFlywheel(actual);
            Pose goal = target.get();
            // Under the limit it's the turret's shot, and the solver solves it once for both
            flywheelShot = (velocity == actual ? shotSolver : limitedSolver).solve(pose, velocity, goal);
            if (manual) {
                // One fixed speed whatever the distance (the shot above is only for the readouts)
                usingTable = false;
                overCap = false;
                updateZone(pose);
                targetVelocity = Math.min(manualSpeed() + velocityNudge, FLYWHEEL_SPEED_CAP);
                return;
            }
            usingTable = USE_SHOT_TABLE && !ShotTable.isEmpty();
            if (usingTable) {
                tableDistance = tableDistance(pose, velocity, goal, flywheelShot);
                tableVelocity = ShotTable.velocityAt(tableDistance);
                targetVelocity = tableVelocity + velocityNudge;
            } else {
                targetVelocity = flywheelShot.flywheelVelocity + velocityNudge;
            }
            // Too far to score: hold a shooting speed rather than spin up for it, so stopping to shoot doesn't wait
            // for the flywheel to coast back down (it can't brake)
            overCap = targetVelocity > FLYWHEEL_SPEED_CAP;
            if (overCap) {
                double hold = Double.isNaN(lastInRange) ? FLYWHEEL_OUT_OF_RANGE_VELOCITY : lastInRange;
                targetVelocity = Math.min(hold + velocityNudge, FLYWHEEL_SPEED_CAP);
            } else {
                lastInRange = targetVelocity - velocityNudge;
            }
        }).setEnd(end -> {
            flywheelShot = null;
            usingTable = false;
            overCap = false;
        }).requiring(flywheel);
    }

    /**
     * Hold whatever speed the supplier gives (ticks/sec), no nudge. For the Shot Table Calibration, where the
     * operator sets the speed by hand. Runs until {@link #idle()}.
     */
    public Command holdVelocity(DoubleSupplier velocity) {
        return infinite(() -> targetVelocity = velocity.getAsDouble()).requiring(flywheel);
    }

    /** The robot's velocity slowed to FLYWHEEL_MOVE_LIMIT (the same object if it's already under). */
    private static Velocity limitForFlywheel(Velocity velocity) {
        double speed = Math.hypot(velocity.vx, velocity.vy);
        double limit = Math.max(0, FLYWHEEL_MOVE_LIMIT);
        if (speed <= limit) return velocity;
        double scale = limit / speed;
        return new Velocity(velocity.vx * scale, velocity.vy * scale, velocity.omega);
    }

    /**
     * The distance to look up in the shot table. The table is for standing shots, so a moving robot looks up the
     * distance from where the ball's inherited motion would carry the turret by the time the ball arrives (the
     * "virtual target"): driving toward the hive needs a shorter shot, away a longer one. Taken from the same
     * look-ahead pose the solver aims from. Standing still, it's just {@link #distanceTo}.
     */
    private double tableDistance(Pose pose, Velocity velocity, Pose target, Shot shot) {
        Pose ahead = new Pose(
                pose.x() + velocity.vx * AIM_LOOKAHEAD,
                pose.y() + velocity.vy * AIM_LOOKAHEAD,
                pose.heading() + velocity.omega * AIM_LOOKAHEAD);
        Pose pivot = ShotSolver.turretPivot(ahead);
        double x = pivot.x(), y = pivot.y();
        if (SHOOT_ON_THE_MOVE && shot.feasible) {
            x += velocity.vx * shot.timeOfFlight;
            y += velocity.vy * shot.timeOfFlight;
        }
        return Math.hypot(target.x() - x, target.y() - y);
    }

    /** Spin the flywheel at the fixed TARGET_VELOCITY. Used by the Flywheel Tuner. */
    public Command spinUp() {
        return instant(() -> targetVelocity = TARGET_VELOCITY).requiring(flywheel);
    }

    public Command idle() {
        return instant(() -> targetVelocity = 0).requiring(flywheel);
    }

    public Command toggleFlywheel() {
        return conditional(this::isSpinning, idle(), spinUp());
    }

    /** @param direction +1 faster, -1 slower, by VELOCITY_NUDGE */
    public Command nudgeVelocity(int direction) {
        return nudgeVelocityBy(direction * VELOCITY_NUDGE);
    }

    /** Add this many ticks/sec (negative: slower) to the operator's flywheel nudge. */
    public Command nudgeVelocityBy(double ticksPerSec) {
        return instant(() -> velocityNudge += ticksPerSec);
    }

    /**
     * Unjam on: the flywheel runs backward at UNJAM_FLYWHEEL_POWER (open loop, gentle) whatever command holds its
     * speed. Off: back to that speed. Doesn't require the flywheel, so enableFlywheel() keeps running underneath.
     */
    public Command unjam(boolean on) {
        return instant(() -> unjamming = on);
    }

    public boolean isUnjamming() {
        return unjamming;
    }

    // ---- Turret and hood commands ----

    /** Turn to a robot-relative angle (radians, 0 = forward, CCW positive). Finishes once on target. */
    public Command turnTurretTo(double angle) {
        return Command.build()
                .setStart(() -> setTurretTarget(angle, 0))
                .setDone(this::isTurretOnTarget)
                .requiring(turretLock);
    }

    /** Move the hood to a launch angle (radians, kept to the hood range). Finishes once it's there. */
    public Command setHood(double angle) {
        return Command.build()
                .setStart(() -> hoodTarget = ShotSolver.clampHood(angle))
                .setDone(this::isHoodOnTarget)
                .requiring(hood);
    }

    /**
     * Keep the turret and hood on the shot at the target (leading it while the robot moves), plus the operator's
     * turret nudge. With HOOD_COMPENSATION, while enableFlywheel() runs on the shot model, the hood and turret follow
     * the shot for the flywheel's measured speed; otherwise the plan. Runs until interrupted.
     *
     * @param target center of a hive cell's opening, heading pointing out of it
     */
    public Command aimAt(Supplier<Pose> robotPose, Supplier<Velocity> robotVelocity, Supplier<Pose> target) {
        return infinite(() -> {
            Pose pose = robotPose.get();
            Velocity velocity = robotVelocity.get();
            Pose goal = target.get();
            turretShot = shotSolver.solve(pose, velocity, goal);
            Shot aim = turretShot;
            hoodShot = null;
            if (isHoodCompensating()) {
                // The nudge comes off the measured speed, so nudging the flywheel still sends the ball longer / shorter
                // instead of the hood taking it back out
                double exitSpeed = (flywheelVelocity - velocityNudge) / FLYWHEEL_TICKS_PER_EXIT_SPEED;
                hoodShot = shotSolver.solveHood(pose, velocity, goal, exitSpeed, turretShot.hoodAngle);
                if (hoodShot.feasible) aim = hoodShot;
            }
            setTurretTarget(aim.turretAngle + turretNudge, aim.turretRate);
            if (manual) updateZone(pose);
            hoodTarget = ShotSolver.clampHood(hoodFor(aim));
        }).setEnd(end -> {
            // Hold the last angle; a leftover feedforward would drag the turret off it
            turretTargetRate = 0;
            turretShot = null;
            hoodShot = null;
            hoodFromTable = false;
        }).requiring(turretLock, hood);
    }

    /**
     * Where aimAt() puts the hood: the hand-set angle if there is one, else the shot table's hood while the flywheel
     * runs on the table and its entries have one, else the shot's. The operator's hood nudge goes on top of the last
     * two.
     */
    private double hoodFor(Shot aim) {
        hoodFromTable = false;
        if (!Double.isNaN(hoodOverride)) return hoodOverride;
        if (manual) return manualHoodAngle() + hoodNudge;
        if (usingTable) {
            double position = ShotTable.hoodAt(tableDistance);
            if (!Double.isNaN(position)) {
                hoodFromTable = true;
                return hoodAngleAt(position) + hoodNudge;
            }
        }
        return aim.hoodAngle + hoodNudge;
    }

    /**
     * Hold the hood at this launch angle (radians, kept to the hood range) whatever the shot says; NaN goes back to
     * the shot. For the Shot Table Calibration, where the operator sets the hood by hand.
     */
    public void setHoodOverride(double angle) {
        hoodOverride = Double.isNaN(angle) ? Double.NaN : ShotSolver.clampHood(angle);
        if (!Double.isNaN(hoodOverride)) hoodTarget = hoodOverride;
    }

    /** True while aimAt() takes the hood from the shot table. */
    public boolean isHoodFromTable() {
        return hoodFromTable;
    }

    /** @param direction +1 left (CCW), -1 right */
    public Command nudgeTurret(int direction) {
        return instant(() -> turretNudge += direction * TURRET_NUDGE);
    }

    /**
     * Hood launch angle nudge by HOOD_NUDGE, on top of whatever aimAt() picks (model, compensation or shot table).
     *
     * @param direction +1 steeper (higher arc), -1 flatter
     */
    public Command nudgeHood(int direction) {
        return instant(() -> hoodNudge += direction * HOOD_NUDGE);
    }

    /** Set the hood nudge straight (radians, + steeper, - flatter). Auto starts with AUTO_HOOD_OFFSET_DEG. */
    public void setHoodNudge(double radians) {
        hoodNudge = radians;
    }

    /** Set the turret nudge straight (radians, + left / CCW, - right). Auto starts with AUTO_TURRET_OFFSET_DEG. */
    public void setTurretNudge(double radians) {
        turretNudge = radians;
    }

    /** Zero the operator's flywheel, hood and turret nudges. */
    public Command clearNudges() {
        return instant(() -> {
            velocityNudge = 0;
            hoodNudge = 0;
            turretNudge = 0;
        });
    }

    // ---- Aiming math ----

    /** Inches from the turret pivot to a field position. */
    public double distanceTo(Pose robotPose, Pose target) {
        Pose pivot = ShotSolver.turretPivot(robotPose);
        return Math.hypot(target.x() - pivot.x(), target.y() - pivot.y());
    }

    /**
     * Hood servo position for a launch angle (radians): HOOD_MIN_POSITION is HOOD_MIN_ANGLE, HOOD_MAX_POSITION is
     * HOOD_MAX_ANGLE, and angles in between are spread evenly between them. Kept to 0..1.
     */
    public static double hoodPosition(double angle) {
        double f = (angle - HOOD_MIN_ANGLE) / (HOOD_MAX_ANGLE - HOOD_MIN_ANGLE); // 0 at min, 1 at max
        return Range.clip(HOOD_MIN_POSITION + f * (HOOD_MAX_POSITION - HOOD_MIN_POSITION), 0, 1);
    }

    /** Launch angle (radians) for a hood servo position: the inverse of {@link #hoodPosition}. */
    public static double hoodAngleAt(double position) {
        double f = (position - HOOD_MIN_POSITION) / (HOOD_MAX_POSITION - HOOD_MIN_POSITION); // 0 at min, 1 at max
        return HOOD_MIN_ANGLE + f * (HOOD_MAX_ANGLE - HOOD_MIN_ANGLE);
    }

    // ---- State ----

    public boolean isSpinning() {
        return targetVelocity != 0;
    }

    /** Within the speed error the current shot can take (VELOCITY_TOLERANCE when not aiming at a target). */
    public boolean isFlywheelAtSpeed() {
        return isSpinning() && Math.abs(targetVelocity - flywheelVelocity) <= flywheelTolerance();
    }

    private double flywheelTolerance() {
        if (manual) return SHOT_TABLE_TOLERANCE;
        if (usingTable) {
            // The model's margin as a fraction of the speed, applied to the table's speed
            if (flywheelShot == null || !flywheelShot.feasible || flywheelShot.exitSpeed <= 0) return SHOT_TABLE_TOLERANCE;
            return tableVelocity * flywheelShot.speedTolerance / flywheelShot.exitSpeed * READY_WINDOW_FRACTION;
        }
        if (flywheelShot == null || !flywheelShot.feasible) return VELOCITY_TOLERANCE;
        return flywheelShot.speedTolerance * FLYWHEEL_TICKS_PER_EXIT_SPEED * READY_WINDOW_FRACTION;
    }

    /**
     * The hood is following the flywheel's measured speed: HOOD_COMPENSATION is on and the flywheel is running on the
     * shot model (not the shot table, not a hand-held speed), and not unjamming (the measured speed means nothing then).
     */
    public boolean isHoodCompensating() {
        return HOOD_COMPENSATION && isSpinning() && !unjamming && flywheelShot != null && !usingTable && !manual;
    }

    /** With hood compensation, a hood angle in range gets the ball in at the flywheel's measured speed. */
    private boolean hoodCanMakeUp() {
        return hoodShot != null && hoodShot.feasible;
    }

    /** Manual shot on: every shot at MANUAL_FLYWHEEL_SPEED and MANUAL_HOOD_FROM_VERTICAL_DEG (no table, no model). */
    public boolean isManualShot() {
        return manual;
    }

    public void setManualShot(boolean on) {
        manual = on;
    }

    /** Auto: with the manual shot on, pick the CLOSE / FAR preset by launch zone (AUTO_CLOSE_* / AUTO_FAR_*). */
    public void setManualShotByZone(boolean on) {
        manualByZone = on;
    }

    private void updateZone(Pose pose) {
        // Alliance.apply is its own inverse: our side's (red) coordinates
        inFarZone = MatchState.alliance.apply(pose).y() > AUTO_FAR_ZONE_Y;
    }

    private double manualSpeed() {
        if (!manualByZone) return MANUAL_FLYWHEEL_SPEED;
        return inFarZone ? AUTO_FAR_FLYWHEEL_SPEED : AUTO_CLOSE_FLYWHEEL_SPEED;
    }

    private double manualHoodFromVerticalDeg() {
        if (!manualByZone) return MANUAL_HOOD_FROM_VERTICAL_DEG;
        return inFarZone ? AUTO_FAR_HOOD_FROM_VERTICAL_DEG : AUTO_CLOSE_HOOD_FROM_VERTICAL_DEG;
    }

    /** Switch between the manual shot and the shot table (TeleOp gamepad 2 triangle). */
    public Command toggleManualShot() {
        return instant(() -> manual = !manual);
    }

    /** The manual hood as a launch angle (radians): 90° minus the team's from-vertical angle. */
    private double manualHoodAngle() {
        return Math.toRadians(90 - manualHoodFromVerticalDeg());
    }

    /** One line on the shot mode for telemetry. */
    public String shotModeSummary() {
        if (!manual) return "Shot mode: TABLE (G2 triangle: manual)";
        double angle = ShotSolver.clampHood(manualHoodAngle());
        String zone = !manualByZone ? "" : inFarZone ? " FAR" : " CLOSE";
        return String.format("Shot mode: MANUAL%s  %.0f ticks/s, hood %.1f° from vertical (%.1f° launch, servo %.3f)",
                zone, manualSpeed(), 90 - Math.toDegrees(angle), Math.toDegrees(angle), hoodPosition(angle));
    }

    /** True while the flywheel speed comes from the shot table rather than the shot model. */
    public boolean isUsingShotTable() {
        return usingTable;
    }

    /** The distance the shot table was last looked up at (inches), while {@link #isUsingShotTable()}. */
    public double getTableDistance() {
        return tableDistance;
    }

    public double getFlywheelVelocity() {
        return flywheelVelocity;
    }

    /** Power the flywheel control set this loop, 0 when off. */
    public double getFlywheelPower() {
        return flywheelPower;
    }

    /** Battery volts the flywheel feedforward used this loop (read a few times a second while spinning). */
    public double getBatteryVolts() {
        return batteryVolts;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getVelocityNudge() {
        return velocityNudge;
    }

    /** Robot-relative turret angle in radians, as of the last {@link #update()}. */
    public double getTurretAngle() {
        return turretAngle;
    }

    /**
     * The turret's angle read from its encoder now, radians: for init, when update() (which drives it) doesn't run.
     * Keeps counting the encoder's wraps, so call it often enough (every loop) while the turret might be turned.
     */
    public double readTurretAngle() {
        turretEncoder.setZero(Math.toRadians(TURRET_ENCODER_ZERO)); // follows live edits from the tuners
        return turretEncoder.update(readEncoder());
    }

    /** The encoder's own angle (degrees, 0-360) as of the last read: TURRET_ENCODER_ZERO is this facing forward. */
    public double getEncoderDegrees() {
        return Math.toDegrees(encoderRadians(encoderVolts));
    }

    /** The encoder's voltage as of the last read. */
    public double getEncoderVolts() {
        return encoderVolts;
    }

    /** Reads the analog encoder: radians, 0 to 2π. */
    private double readEncoder() {
        encoderVolts = turretEncoderInput.getVoltage();
        return encoderRadians(encoderVolts);
    }

    private static double encoderRadians(double volts) {
        double turn = Range.clip(volts / TURRET_ENCODER_MAX_VOLTAGE, 0, 1);
        return 2 * Math.PI * (TURRET_ENCODER_REVERSED ? 1 - turn : turn);
    }

    public double getTurretTargetAngle() {
        return turretTargetAngle;
    }

    public double getTurretNudge() {
        return turretNudge;
    }

    /** The operator's hood nudge (radians, + steeper). */
    public double getHoodNudge() {
        return hoodNudge;
    }

    /** Power both turret servos got this loop. */
    public double getTurretPower() {
        return turretPower;
    }

    /** Launch angle the hood is sent to (radians). */
    public double getHoodTarget() {
        return hoodTarget;
    }

    /** Where the hood probably is (radians): it moves toward the target at HOOD_SPEED. */
    public double getHoodAngle() {
        return hoodEstimate;
    }

    /**
     * Within the angle error the current shot can take (TURRET_ANGLE_TOLERANCE when not aiming at a target) of where
     * the shot wants the turret, before clipping. A target just past a soft limit, with the turret parked on it, still
     * counts when it's that close; one deep in the blind zone behind the robot is far off and doesn't.
     */
    public boolean isTurretOnTarget() {
        return Math.abs(Angle.normalizeSigned(turretWantedAngle - getTurretAngle())) <= turretTolerance();
    }

    /**
     * The turret is held at a soft limit ({@link #getTurretMinAngle()} / {@link #getTurretMaxAngle()}), usually
     * because the shot needs it turned past one, so the drivetrain has to turn instead.
     */
    public boolean isTurretAtLimit() {
        double[] limits = turretLimits();
        return turretTargetAngle == limits[0] || turretTargetAngle == limits[1];
    }

    /**
     * The lowest turret angle (radians) the turret is sent to: TURRET_MIN_ANGLE, or in POSITION mode higher if the
     * servos reach TURRET_SERVO_MIN_POSITION / MAX_POSITION first.
     */
    public double getTurretMinAngle() {
        return turretLimits()[0];
    }

    /** The highest turret angle (radians) the turret is sent to; see {@link #getTurretMinAngle()}. */
    public double getTurretMaxAngle() {
        return turretLimits()[1];
    }

    /** {min, max} turret angle: the angle soft limits, narrowed in POSITION mode to what the servo limits allow. */
    private double[] turretLimits() {
        if (!positionMode) return new double[] {TURRET_MIN_ANGLE, TURRET_MAX_ANGLE};
        return TurretServoMap.angleLimits(TURRET_MIN_ANGLE, TURRET_MAX_ANGLE, leftServoMin(), leftServoMax(),
                TURRET_SERVO_ZERO_POSITION, TURRET_SERVO_DEG_PER_UNIT);
    }

    // The left servo's position range: TURRET_SERVO_MIN / MAX_POSITION, and narrower by the right one's trim, so the
    // right one (left + trim) stays inside them too
    private static double leftServoMin() {
        double min = TURRET_SERVO_MIN_POSITION;
        return TURRET_RIGHT_SERVO_ENABLED ? Math.max(min, min - TURRET_RIGHT_SERVO_TRIM) : min;
    }

    private static double leftServoMax() {
        double max = TURRET_SERVO_MAX_POSITION;
        return TURRET_RIGHT_SERVO_ENABLED ? Math.min(max, max - TURRET_RIGHT_SERVO_TRIM) : max;
    }

    private double turretTolerance() {
        Shot shot = getAimShot();
        if (shot == null || !shot.feasible) return TURRET_ANGLE_TOLERANCE;
        return shot.angleTolerance * READY_WINDOW_FRACTION;
    }

    /** The hood has (probably) got to within the hood error the current shot can take. */
    public boolean isHoodOnTarget() {
        return Math.abs(hoodTarget - hoodEstimate) <= hoodTolerance();
    }

    private double hoodTolerance() {
        Shot shot = getAimShot();
        if (shot == null || !shot.feasible || shot.hoodTolerance <= 0) return HOOD_ANGLE_TOLERANCE;
        return shot.hoodTolerance * READY_WINDOW_FRACTION;
    }

    /** False when aiming at a target that no flywheel speed can reach from here (e.g. too close for the hood). */
    public boolean hasShot() {
        if (manual) return true; // fixed shot: the driver decides where it scores from
        if (overCap) return false; // farther than we ever score from
        // With the table, "in range" is the table's measured range: the model's reach no longer decides it.
        // An infeasible model shot still points the turret straight at the target, which is right standing still.
        if (usingTable) return ShotTable.covers(tableDistance);
        return (flywheelShot == null || flywheelShot.feasible) && (turretShot == null || turretShot.feasible);
    }

    /** The ball's speed is right for the shot: the hood can make up for it (hood compensation), or it's at target. */
    private boolean isSpeedOk() {
        return isHoodCompensating() ? hoodCanMakeUp() : isFlywheelAtSpeed();
    }

    /** There's a shot, the ball's speed is right, the turret and hood are on target, and it isn't unjamming. */
    public boolean isReady() {
        return hasShot() && isAimedAndAtSpeed();
    }

    /**
     * Ready apart from {@link #hasShot()}: speed, turret and hood on target, whether or not the shot table (or the
     * model) covers this distance. Auto fires on this, the way the driver fires in TeleOp.
     */
    public boolean isAimedAndAtSpeed() {
        return !unjamming && isSpeedOk() && isTurretOnTarget() && isHoodOnTarget();
    }

    public Status getStatus() {
        if (!isSpinning()) return Status.OFF;
        if (isReady()) return Status.READY;
        if (!hasShot()) return Status.NO_SHOT;
        return isSpeedOk() ? Status.AIMING : Status.SPINNING_UP;
    }

    /**
     * The planned shot the turret (else the flywheel) is following, or null when neither is aiming at a target. Its
     * exit speed is the plan's, so it's the one to calibrate the flywheel against.
     */
    public Shot getShot() {
        return turretShot != null ? turretShot : flywheelShot;
    }

    /** The shot the turret and hood are actually following: the hood compensation's when it has one, else the plan. */
    public Shot getAimShot() {
        return hoodCanMakeUp() ? hoodShot : getShot();
    }

    // ---- Setup ----

    /**
     * Tell the launcher roughly where the turret is right now, e.g. the angle Auto left it at. The encoder is absolute
     * within a wrap, so this only picks the wrap: the turret has to be within ±60° of this.
     */
    public void setCurrentTurretAngle(double angle) {
        turretEncoder.resetNear(angle);
        turretAngle = readTurretAngle();
        lastTurretAngle = turretAngle;
    }

    /**
     * Kept to the soft limits ({@link #getTurretMinAngle()}, {@link #getTurretMaxAngle()}), so targets past the limits need the drivetrain to turn. Past
     * them, the turret parks on the limit the target left through and stays there until the target is back in range
     * (TurretLimits), rather than swinging between the limits as the target crosses straight behind the robot.
     * @param rate how fast the target is moving (radians/sec), for the feedforward
     */
    private void setTurretTarget(double angle, double rate) {
        turretWantedAngle = Angle.normalizeSigned(angle);
        double[] limits = turretLimits();
        turretTargetAngle = TurretLimits.target(turretWantedAngle, turretTargetAngle, turretTargetClipped,
                limits[0], limits[1]);
        turretTargetClipped = turretTargetAngle != turretWantedAngle;
        // Parked on a soft limit: don't push into it
        turretTargetRate = turretTargetClipped ? 0 : rate;
    }

    /**
     * Set the turret's target straight, for the Turret Auto Tuner: an angle (radians, kept to the soft limits) and how
     * fast it's moving (radians/sec), which POSITION mode leads by TURRET_SERVO_LEAD_S. Don't run a turret command at
     * the same time; update() then drives the turret to it.
     */
    public void setTurretTargetDirect(double angle, double rate) {
        setTurretTarget(angle, rate);
    }

    /**
     * Power straight to both turret servos, no PID: for the Turret Auto Tuner's friction test. Don't call update()
     * while using it (update() runs the PID, which sets the power again). Does nothing in POSITION mode.
     */
    public void setTurretPowerDirect(double power) {
        setTurretPower(power);
    }

    private void setTurretPower(double power) {
        if (positionMode) return;
        turretPower = power;
        turretLeft.setPower(power);
        turretRight.setPower(power);
    }

    /** Whether the turret runs in POSITION mode (Axons in servo mode) rather than CR_PID. */
    public boolean isTurretPositionMode() {
        return positionMode;
    }

    /** POSITION mode: the left servo's position last sent (0..1), NaN before the first or in CR_PID mode. */
    public double getTurretServoPosition() {
        return turretServoPosition;
    }

    /**
     * POSITION mode: the right servo's position last sent (0..1, the left one's plus TURRET_RIGHT_SERVO_TRIM), NaN
     * before the first, while it's limp (TURRET_RIGHT_SERVO_ENABLED false) or in CR_PID mode.
     */
    public double getTurretRightServoPosition() {
        return turretRightSent;
    }

    /** POSITION mode: re-pick the encoder's wrap from the commanded angle (on by default; the tuner's calibration turns it off). */
    public void setTurretRewrapEnabled(boolean enabled) {
        turretRewrapEnabled = enabled;
    }

    /** POSITION mode: how many times the encoder's wrap was re-picked from where the servos hold the turret. */
    public int getTurretRewraps() {
        return turretRewraps;
    }

    @Override
    public void start() {
        flywheelTimer.reset();
        flywheelController.reset();
        velocityObserver.reset();
        turretTimer.reset();
        turretIntegral = 0;
        lastTurretError = 0;
        lastTurretAngle = turretAngle;
        if (positionMode) {
            // The first update sends both servos a position, then turns their signal on: not here, or they'd jump to
            // whatever pulse the hub last had before being told where to go
            turretServoPosition = turretRightSent = Double.NaN;
            turretHeld.reset();
        }
        hoodTimer.reset();
        // No feedback from the hood servo: assume it's where it was last sent (or about to be, at the first start)
        hoodEstimate = hoodTarget;
        sendHood();
    }

    @Override
    public void update() {
        double dt = flywheelTimer.seconds();
        flywheelTimer.reset();
        if (isSpinning() && batteryTimer.seconds() > 0.25) {
            batteryTimer.reset();
            double volts = battery.getVoltage();
            if (volts > 6) batteryVolts = volts; // ignore a bad read
        }
        // Predict with the power that drove the flywheel over dt, then correct with exact encoder ticks
        flywheelVelocity = velocityObserver.update(flywheel.getCurrentPosition(), flywheelPower, batteryVolts, dt);
        turretAngle = readTurretAngle();
        updateFlywheel(dt);
        updateTurret();
        updateHood();
    }

    private void updateFlywheel(double dt) {
        if (unjamming) {
            // Open loop: the controller only drives forward. Its integral and last error start fresh on release
            flywheelController.reset();
            flywheelPower = UNJAM_FLYWHEEL_POWER;
        } else {
            flywheelPower = flywheelController.power(targetVelocity, flywheelVelocity, batteryVolts, dt);
        }
        flywheel.setPower(flywheelPower);
    }

    private void updateTurret() {
        if (positionMode) updateTurretPosition();
        else updateTurretPid();
    }

    /**
     * POSITION mode: send the servos the target angle (plus TURRET_SERVO_LEAD_S of its motion, for their lag). The
     * servos hold it with their own loop; the encoder only reports where the turret got to.
     * The encoder is only absolute within 120° of turret, and a servo swinging at full speed through a slow loop can
     * make it miss a wrap: then, with the target held a moment, the reading is off from the commanded angle by about a
     * multiple of 120°, and the wrap is re-picked nearest where the servos hold the turret.
     */
    private void updateTurretPosition() {
        double dt = turretTimer.seconds();
        turretTimer.reset();
        if (dt > 0) turretVelocity = (turretAngle - lastTurretAngle) / dt;
        lastTurretAngle = turretAngle;

        double[] limits = turretLimits();
        double angle = Range.clip(turretTargetAngle + turretTargetRate * TURRET_SERVO_LEAD_S, limits[0], limits[1]);
        if (Math.abs(angle - turretCommanded) > Math.toRadians(2)) turretHeld.reset();
        turretCommanded = angle;
        sendTurretPosition(TurretServoMap.position(angle, TURRET_SERVO_ZERO_POSITION, TURRET_SERVO_DEG_PER_UNIT));

        double error = turretAngle - turretCommanded;
        double wraps = Math.round(error / TURRET_WRAP);
        if (turretRewrapEnabled && wraps != 0 && turretHeld.seconds() > TURRET_REWRAP_HOLD_S
                && Math.abs(error - wraps * TURRET_WRAP) < TURRET_REWRAP_WINDOW) {
            turretEncoder.resetNear(turretCommanded);
            turretAngle = readTurretAngle();
            lastTurretAngle = turretAngle;
            turretRewraps++;
        }
    }

    // One encoder wrap, in turret radians, and how close to a whole number of them an error has to be to count as one
    private static final double TURRET_WRAP = 2 * Math.PI / TURRET_ENCODER_RATIO;
    private static final double TURRET_REWRAP_WINDOW = Math.toRadians(25);
    private static final double TURRET_REWRAP_HOLD_S = 0.5;

    /**
     * Both servos to a position; only when it moved more than TURRET_SERVO_RESEND_DEG (servo writes cost loop time).
     * Kept to TURRET_SERVO_MIN / MAX_POSITION (the angle limits already are; this is the last guard).
     */
    private void sendTurretPosition(double position) {
        position = Range.clip(position, leftServoMin(), leftServoMax());
        double resend = TURRET_SERVO_RESEND_DEG / Math.abs(TURRET_SERVO_DEG_PER_UNIT);
        if (Double.isNaN(turretServoPosition) || Math.abs(position - turretServoPosition) >= resend) {
            boolean first = Double.isNaN(turretServoPosition);
            turretLeftPos.setPosition(position);
            // The SDK skips resending a position it already sent, and with it the signal coming back on after stop()
            if (first) turretLeftPos.setPwmEnable();
            turretServoPosition = position;
        }
        if (TURRET_RIGHT_SERVO_ENABLED) {
            double right = Range.clip(turretServoPosition + TURRET_RIGHT_SERVO_TRIM,
                    TURRET_SERVO_MIN_POSITION, TURRET_SERVO_MAX_POSITION);
            if (Double.isNaN(turretRightSent) || turretRightLimp || Math.abs(right - turretRightSent) > 1e-4) {
                turretRightPos.setPosition(right);
                turretRightPos.setPwmEnable();
                turretRightLimp = false;
                turretRightSent = right;
            }
        } else if (!turretRightLimp) {
            turretRightPos.setPwmDisable(); // limp, so it doesn't fight the left one
            turretRightLimp = true;
            turretRightSent = Double.NaN;
        }
    }

    /** CR_PID mode: PID + kS + velocity feedforward on the encoder angle, as power to both CR servos. */
    private void updateTurretPid() {
        double dt = turretTimer.seconds();
        turretTimer.reset();
        if (dt <= 0) return;

        double error = turretTargetAngle - turretAngle;
        // Anti-windup: dump the integral when the error crosses zero
        if (Math.signum(error) != Math.signum(lastTurretError)) turretIntegral = 0;
        turretIntegral += error * dt;
        // Derivative of the error from the measured speed and the target's known rate (not by differencing the
        // error), so a new target doesn't kick the output
        turretVelocity = (turretAngle - lastTurretAngle) / dt;
        lastTurretError = error;
        lastTurretAngle = turretAngle;

        double power = TURRET_KP * error + TURRET_KI * turretIntegral + TURRET_KD * (turretTargetRate - turretVelocity)
                + TURRET_KV * turretTargetRate;
        if (Math.abs(error) > TURRET_KS_DEADBAND) power += TURRET_KS * Math.signum(error);
        setTurretPower(Range.clip(power, -TURRET_MAX_POWER, TURRET_MAX_POWER));
    }

    private void updateHood() {
        double dt = hoodTimer.seconds();
        hoodTimer.reset();
        double step = HOOD_SPEED * dt;
        hoodEstimate += Range.clip(hoodTarget - hoodEstimate, -step, step);
        sendHood();
    }

    /** Send the hood's position when it changes: servo writes are separate hub commands, not part of the bulk read. */
    private void sendHood() {
        double position = hoodPosition(hoodTarget);
        if (Double.isNaN(hoodPositionSent) || Math.abs(position - hoodPositionSent) > 1e-4) {
            hood.setPosition(position);
            hoodPositionSent = position;
        }
    }

    @Override
    public void stop() {
        targetVelocity = 0;
        unjamming = false;
        flywheelPower = 0;
        flywheel.setPower(0);
        if (positionMode) {
            // Limp, as the CR servos are at zero power
            turretLeftPos.setPwmDisable();
            turretRightPos.setPwmDisable();
            turretRightLimp = true;
            turretServoPosition = turretRightSent = Double.NaN;
        } else {
            setTurretPower(0);
        }
        // The hood servo holds its last position
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        telemetry.addData("Launcher ready", isReady());
        telemetry.addData("Flywheel target / actual", "%.0f / %.0f", targetVelocity, flywheelVelocity);
        if (overCap) telemetry.addData("Flywheel", "too far to score (needs over %.0f): holding %.0f",
                FLYWHEEL_SPEED_CAP, targetVelocity);
        telemetry.addData("Flywheel power (" + (unjamming ? "UNJAM" : FLYWHEEL_CONTROL) + ")", "%.2f at %.1f V",
                flywheelPower, batteryVolts);
        telemetry.addData("Turret target / actual (deg)", "%.1f / %.1f",
                Math.toDegrees(turretTargetAngle), Math.toDegrees(getTurretAngle()));
        if (turretTargetClipped) {
            telemetry.addData("Turret wanted (deg)", "%.1f, past its limit", Math.toDegrees(turretWantedAngle));
        }
        telemetry.addData("Turret turn speed target / actual (deg/s)", "%.0f / %.0f",
                Math.toDegrees(turretTargetRate), Math.toDegrees(turretVelocity));
        if (positionMode) {
            telemetry.addData("Turret servo (POSITION)", "%.3f%s, rewraps %d", turretServoPosition,
                    TURRET_RIGHT_SERVO_ENABLED ? String.format(", right %.3f", turretRightSent) : ", right off",
                    turretRewraps);
        } else {
            telemetry.addData("Turret power", "%.2f", turretPower);
        }
        telemetry.addData("Turret encoder", "%.1f° (%.3f V)", getEncoderDegrees(), encoderVolts);
        telemetry.addData("Hood target / estimate (deg)", "%.1f / %.1f   servo %.3f",
                Math.toDegrees(hoodTarget), Math.toDegrees(hoodEstimate), hoodPosition(hoodTarget));
        if (isHoodCompensating()) {
            telemetry.addData("Hood compensation", hoodCanMakeUp()
                    ? String.format("following %.0f in/s (plan %.0f°)", hoodShot.exitSpeed,
                            turretShot != null ? Math.toDegrees(turretShot.hoodAngle) : Double.NaN)
                    : "no hood angle reaches at this flywheel speed: holding the plan");
        }
        if (manual) telemetry.addLine(shotModeSummary());
        if (usingTable) {
            telemetry.addData("Shot table", "%.0f in → %.0f ticks/s%s%s   [%s]", tableDistance, tableVelocity,
                    hoodFromTable ? String.format(", hood %.1f°", Math.toDegrees(hoodTarget)) : ", hood from the model",
                    ShotTable.covers(tableDistance) ? "" : " (out of range)", ShotTable.getSource());
        } else if (USE_SHOT_TABLE) {
            telemetry.addLine("Shot table empty: flywheel speed from the shot model");
        }
        Shot shot = getAimShot();
        if (shot == null) return;
        if (!shot.feasible) {
            telemetry.addData("Planned shot", "none from here (%.0f in)", shot.distance);
            return;
        }
        telemetry.addData("Planned shot", "ball %.0f in/s at %.1f°, flight %.2f s, aim ahead %+.1f°, %.0f in",
                shot.exitSpeed, Math.toDegrees(shot.hoodAngle), shot.timeOfFlight, Math.toDegrees(shot.leadAngle),
                shot.distance);
        telemetry.addData("Shot margins", "speed ±%.1f%%, hood ±%.1f°, aim ±%.1f°",
                shot.speedTolerance / shot.exitSpeed * 100, Math.toDegrees(shot.hoodTolerance),
                Math.toDegrees(shot.angleTolerance));
        if (flywheelShot != null && flywheelShot.feasible) {
            // With the nudge set so standing shots go through the middle, this is FLYWHEEL_TICKS_PER_EXIT_SPEED
            telemetry.addData("Calibration (ticks/sec per in/s)", "%.2f", targetVelocity / flywheelShot.exitSpeed);
        }
    }
}
