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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.core.ShotPlanner;
import org.firstinspires.ftc.teamcode.core.ShotPlanner.Shot;
import org.firstinspires.ftc.teamcode.core.ShotTable;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Turreted flywheel shooter with a moving hood. The flywheel holds its speed with our own loop
 * ({@link FlywheelController}, PIDF or bang-bang, see FLYWHEEL_CONTROL), not the hub's. The turret is two Axon servos
 * in CR mode on one pinion (1:1 to the turret), run by a PID loop on the angle from an analog absolute encoder
 * ({@link TurretEncoder} counts its wraps), plus a velocity feedforward so it can track a target while the robot moves.
 * The hood is a positional servo; the code estimates where it has got to from HOOD_SPEED.
 * <p>
 * Shooting: {@link ShotPlanner} plans the flywheel speed and hood angle together, as a pair from the measured
 * {@link ShotTable}, and the turret's aim (leading the target while the robot moves). The hood always goes with the
 * flywheel's speed: while a flywheel command runs, the hood takes the angle from that command's plan.
 * "Ready" means there's a shot from here, the flywheel is at speed, and the turret and hood are on target.
 * Flywheel commands require the flywheel motor, and aiming requires the turret and hood, so aiming and spinning up can
 * run at the same time. The gate and intake do the actual feeding (see Robot).
 */
public class Launcher implements Subsystem {
    /** What the launcher is waiting on. The LED shows this. */
    public enum Status {
        OFF,         // flywheel off
        NO_SHOT,     // out of the shot table's range from here
        SPINNING_UP, // flywheel not at speed yet
        AIMING,      // flywheel at speed, turret or hood not on target yet
        READY
    }

    private final DcMotorEx flywheel;
    private final CRServo turretLeft, turretRight;
    private final AnalogInput turretEncoderInput;
    private final Servo hood;
    private final VoltageSensor battery;

    private double targetVelocity = 0;
    private double flywheelVelocity = 0;
    private double flywheelPower = 0;
    private final FlywheelController flywheelController = new FlywheelController();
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

    // ---- Hood ----
    private double hoodTarget = (HOOD_MIN_ANGLE + HOOD_MAX_ANGLE) / 2; // hood angle commanded (hood travel)
    private double hoodEstimate = hoodTarget; // where the servo has probably got to, from HOOD_SPEED
    private double hoodPositionSent = Double.NaN;
    private final ElapsedTime hoodTimer = new ElapsedTime();

    // Operator corrections for drift in the velocity table or localization. New every OpMode, so they reset each match.
    private double velocityNudge = 0;
    private double turretNudge = 0;

    private final ElapsedTime turretTimer = new ElapsedTime();
    private double turretIntegral = 0;
    private double lastTurretError = 0;
    private double lastTurretAngle = 0;
    private double turretVelocity = 0; // rad/s, measured

    // One planner per command: they can aim at different targets (the flywheel at the odometry cell, the turret at the
    // Limelight-corrected one), and each holds its own last in-range setting
    private final ShotPlanner flywheelPlanner = new ShotPlanner();
    private final ShotPlanner aimPlanner = new ShotPlanner();
    // The flywheel's shot while enableFlywheel() runs, and the turret's while aimAt() runs; null otherwise
    private Shot flywheelShot = null;
    private Shot aimShot = null;
    // The hood angle holdShot() gives, while it runs; NaN otherwise
    private double heldHood = Double.NaN;

    public Launcher(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_MOTOR_NAME);
        flywheel.setDirection(FLYWHEEL_DIRECTION);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down, don't brake the flywheel
        // FlywheelController sets the power; the encoder still counts, so getVelocity() works
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        battery = hardwareMap.voltageSensor.iterator().next();

        turretLeft = hardwareMap.get(CRServo.class, TURRET_LEFT_SERVO_NAME);
        turretRight = hardwareMap.get(CRServo.class, TURRET_RIGHT_SERVO_NAME);
        turretLeft.setDirection(TURRET_LEFT_DIRECTION);
        turretRight.setDirection(TURRET_RIGHT_DIRECTION);
        turretEncoderInput = hardwareMap.get(AnalogInput.class, TURRET_ENCODER_NAME);
        // The encoder is absolute within a wrap: assume the turret starts within ±60° of forward, unless the OpMode
        // says otherwise with setCurrentTurretAngle() (e.g. TeleOp after Auto)
        turretEncoder.resetNear(0);
        turretAngle = readTurretAngle();
        lastTurretAngle = turretAngle;

        hood = hardwareMap.get(Servo.class, HOOD_SERVO_NAME);
    }

    // ---- Flywheel commands ----

    /**
     * Keep the flywheel at the speed {@link ShotPlanner} plans for a shot at the target, plus the operator's nudge.
     * While aimAt() runs, the hood takes this plan's angle, so speed and hood stay a pair. Runs until {@link #idle()}.
     *
     * @param target center of a hive cell's opening
     */
    public Command enableFlywheel(Supplier<Pose> robotPose, Supplier<Velocity> robotVelocity, Supplier<Pose> target) {
        return infinite(() -> {
            flywheelShot = flywheelPlanner.plan(robotPose.get(), robotVelocity.get(), target.get());
            targetVelocity = flywheelShot.flywheelVelocity + velocityNudge;
        }).setEnd(end -> flywheelShot = null).requiring(flywheel);
    }

    /**
     * Hold whatever flywheel speed (ticks/sec, no nudge) and hood angle (radians) the suppliers give: for the Shot
     * Table Calibration, where the operator sets both by hand. The hood follows while aimAt() runs. Runs until
     * {@link #idle()}.
     */
    public Command holdShot(DoubleSupplier velocity, DoubleSupplier hoodAngle) {
        return infinite(() -> {
            targetVelocity = velocity.getAsDouble();
            heldHood = clampHood(hoodAngle.getAsDouble());
        }).setEnd(end -> heldHood = Double.NaN).requiring(flywheel);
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

    /** @param direction +1 faster, -1 slower */
    public Command nudgeVelocity(int direction) {
        return instant(() -> velocityNudge += direction * VELOCITY_NUDGE);
    }

    // ---- Turret and hood commands ----

    /** Turn to a robot-relative angle (radians, 0 = forward, CCW positive). Finishes once on target. */
    public Command turnTurretTo(double angle) {
        return Command.build()
                .setStart(() -> setTurretTarget(angle, 0))
                .setDone(this::isTurretOnTarget)
                .requiring(turretLeft);
    }

    /** Move the hood to an angle (radians, kept to the hood range). Finishes once it's there. */
    public Command setHood(double angle) {
        return Command.build()
                .setStart(() -> hoodTarget = clampHood(angle))
                .setDone(this::isHoodOnTarget)
                .requiring(hood);
    }

    /**
     * Keep the turret on the shot at the target (leading it while the robot moves), plus the operator's turret nudge,
     * and the hood at the angle that goes with the flywheel's speed: the flywheel command's (enableFlywheel's plan or
     * holdShot's), else this shot's own. Runs until interrupted.
     *
     * @param target center of a hive cell's opening
     */
    public Command aimAt(Supplier<Pose> robotPose, Supplier<Velocity> robotVelocity, Supplier<Pose> target) {
        return infinite(() -> {
            aimShot = aimPlanner.plan(robotPose.get(), robotVelocity.get(), target.get());
            setTurretTarget(aimShot.turretAngle + turretNudge, aimShot.turretRate);
            hoodTarget = !Double.isNaN(heldHood) ? heldHood
                    : flywheelShot != null ? flywheelShot.hoodAngle
                    : aimShot.hoodAngle;
        }).setEnd(end -> {
            // Hold the last angle; a leftover feedforward would drag the turret off it
            turretTargetRate = 0;
            aimShot = null;
        }).requiring(turretLeft, hood);
    }

    /** @param direction +1 left (CCW), -1 right */
    public Command nudgeTurret(int direction) {
        return instant(() -> turretNudge += direction * TURRET_NUDGE);
    }

    // ---- Aiming math ----

    /** Inches from the turret pivot to a field position. */
    public double distanceTo(Pose robotPose, Pose target) {
        Pose pivot = ShotPlanner.turretPivot(robotPose);
        return Math.hypot(target.x() - pivot.x(), target.y() - pivot.y());
    }

    /** Kept to HOOD_MIN_ANGLE..HOOD_MAX_ANGLE. */
    public static double clampHood(double angle) {
        return Math.max(HOOD_MIN_ANGLE, Math.min(HOOD_MAX_ANGLE, angle));
    }

    /**
     * Hood servo position for a hood angle (radians): HOOD_MIN_POSITION is HOOD_MIN_ANGLE, HOOD_MAX_POSITION is
     * HOOD_MAX_ANGLE, and angles in between are spread evenly between them. Kept to 0..1.
     */
    public static double hoodPosition(double angle) {
        double f = (angle - HOOD_MIN_ANGLE) / (HOOD_MAX_ANGLE - HOOD_MIN_ANGLE); // 0 at min, 1 at max
        return Range.clip(HOOD_MIN_POSITION + f * (HOOD_MAX_POSITION - HOOD_MIN_POSITION), 0, 1);
    }

    /** Hood angle (radians) for a hood servo position: the inverse of {@link #hoodPosition}. */
    public static double hoodAngleAt(double position) {
        double f = (position - HOOD_MIN_POSITION) / (HOOD_MAX_POSITION - HOOD_MIN_POSITION); // 0 at min, 1 at max
        return HOOD_MIN_ANGLE + f * (HOOD_MAX_ANGLE - HOOD_MIN_ANGLE);
    }

    // ---- State ----

    public boolean isSpinning() {
        return targetVelocity != 0;
    }

    /** Within VELOCITY_TOLERANCE of the target speed. */
    public boolean isFlywheelAtSpeed() {
        return isSpinning() && Math.abs(targetVelocity - flywheelVelocity) <= VELOCITY_TOLERANCE;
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

    /** Power both turret servos got this loop. */
    public double getTurretPower() {
        return turretPower;
    }

    /** Hood angle the hood is sent to (radians). */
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
     * The turret is held at a soft limit (TURRET_MIN_ANGLE / TURRET_MAX_ANGLE), usually because the shot needs it
     * turned past one, so the drivetrain has to turn instead.
     */
    public boolean isTurretAtLimit() {
        return turretTargetAngle == TURRET_MIN_ANGLE || turretTargetAngle == TURRET_MAX_ANGLE;
    }

    private double turretTolerance() {
        return aimShot != null ? aimShot.aimTolerance : TURRET_ANGLE_TOLERANCE;
    }

    /** The hood has (probably) got to within HOOD_ANGLE_TOLERANCE of its target. */
    public boolean isHoodOnTarget() {
        return Math.abs(hoodTarget - hoodEstimate) <= HOOD_ANGLE_TOLERANCE;
    }

    /** False when aiming at a target out of the shot table's range from here (or the table is empty). */
    public boolean hasShot() {
        Shot shot = getShot();
        return shot == null || shot.hasShot;
    }

    /** There's a shot, the flywheel is at speed, and the turret and hood are on target. */
    public boolean isReady() {
        return hasShot() && isFlywheelAtSpeed() && isTurretOnTarget() && isHoodOnTarget();
    }

    public Status getStatus() {
        if (!isSpinning()) return Status.OFF;
        if (isReady()) return Status.READY;
        if (!hasShot()) return Status.NO_SHOT;
        return isFlywheelAtSpeed() ? Status.AIMING : Status.SPINNING_UP;
    }

    /**
     * The shot whose flywheel speed and hood angle are in use: enableFlywheel's, else aimAt's, or null when neither is
     * running.
     */
    public Shot getShot() {
        return flywheelShot != null ? flywheelShot : aimShot;
    }

    /** The shot the turret is following (its lead and flight time): aimAt's, else enableFlywheel's, or null. */
    public Shot getAimShot() {
        return aimShot != null ? aimShot : flywheelShot;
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
     * Kept to [TURRET_MIN_ANGLE, TURRET_MAX_ANGLE], so targets past the limits need the drivetrain to turn. Past
     * them, the turret parks on the limit the target left through and stays there until the target is back in range
     * (TurretLimits), rather than swinging between the limits as the target crosses straight behind the robot.
     * @param rate how fast the target is moving (radians/sec), for the feedforward
     */
    private void setTurretTarget(double angle, double rate) {
        turretWantedAngle = Angle.normalizeSigned(angle);
        turretTargetAngle = TurretLimits.target(turretWantedAngle, turretTargetAngle, turretTargetClipped,
                TURRET_MIN_ANGLE, TURRET_MAX_ANGLE);
        turretTargetClipped = turretTargetAngle != turretWantedAngle;
        // Parked on a soft limit: don't push into it
        turretTargetRate = turretTargetClipped ? 0 : rate;
    }

    /**
     * Power straight to both turret servos, no PID: for the Turret Auto Tuner's friction test. Don't call update()
     * while using it (update() runs the PID, which sets the power again).
     */
    public void setTurretPowerDirect(double power) {
        setTurretPower(power);
    }

    private void setTurretPower(double power) {
        turretPower = power;
        turretLeft.setPower(power);
        turretRight.setPower(power);
    }

    @Override
    public void start() {
        flywheelTimer.reset();
        flywheelController.reset();
        turretTimer.reset();
        turretIntegral = 0;
        lastTurretError = 0;
        lastTurretAngle = turretAngle;
        hoodTimer.reset();
        // No feedback from the hood servo: assume it's where it was last sent (or about to be, at the first start)
        hoodEstimate = hoodTarget;
        sendHood();
    }

    @Override
    public void update() {
        flywheelVelocity = flywheel.getVelocity();
        turretAngle = readTurretAngle();
        updateFlywheel();
        updateTurret();
        updateHood();
    }

    private void updateFlywheel() {
        double dt = flywheelTimer.seconds();
        flywheelTimer.reset();
        if (isSpinning() && batteryTimer.seconds() > 0.25) {
            batteryTimer.reset();
            double volts = battery.getVoltage();
            if (volts > 6) batteryVolts = volts; // ignore a bad read
        }
        flywheelPower = flywheelController.power(targetVelocity, flywheelVelocity, batteryVolts, dt);
        flywheel.setPower(flywheelPower);
    }

    private void updateTurret() {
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
        flywheelPower = 0;
        flywheel.setPower(0);
        setTurretPower(0);
        // The hood servo holds its last position
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        telemetry.addData("Launcher ready", isReady());
        telemetry.addData("Flywheel target / actual", "%.0f / %.0f", targetVelocity, flywheelVelocity);
        telemetry.addData("Flywheel power (" + FLYWHEEL_CONTROL + ")", "%.2f at %.1f V", flywheelPower, batteryVolts);
        telemetry.addData("Turret target / actual (deg)", "%.1f / %.1f",
                Math.toDegrees(turretTargetAngle), Math.toDegrees(getTurretAngle()));
        if (turretTargetClipped) {
            telemetry.addData("Turret wanted (deg)", "%.1f, past its limit", Math.toDegrees(turretWantedAngle));
        }
        telemetry.addData("Turret turn speed target / actual (deg/s)", "%.0f / %.0f",
                Math.toDegrees(turretTargetRate), Math.toDegrees(turretVelocity));
        telemetry.addData("Turret power", "%.2f", turretPower);
        telemetry.addData("Turret encoder", "%.1f° (%.3f V)", getEncoderDegrees(), encoderVolts);
        telemetry.addData("Hood target / estimate (deg)", "%.1f / %.1f   servo %.3f",
                Math.toDegrees(hoodTarget), Math.toDegrees(hoodEstimate), hoodPosition(hoodTarget));
        Shot shot = getShot();
        if (shot == null) return;
        telemetry.addData("Shot table", "%.0f in → %.0f ticks/s, hood %.1f°%s   [%s]", shot.distance,
                shot.flywheelVelocity, Math.toDegrees(shot.hoodAngle),
                shot.hasShot ? "" : " (out of range: holding)", ShotTable.getSource());
        Shot aim = getAimShot();
        telemetry.addData("Aim", "ahead %+.1f°, ±%.1f°, flight %.2f s", Math.toDegrees(aim.leadAngle),
                Math.toDegrees(aim.aimTolerance), aim.timeOfFlight);
    }
}
