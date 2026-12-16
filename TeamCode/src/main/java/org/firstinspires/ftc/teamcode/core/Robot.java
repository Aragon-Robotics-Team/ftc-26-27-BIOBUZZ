package org.firstinspires.ftc.teamcode.core;

// import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
// import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
// import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Gate.AUTO_PULSES;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Gate.AUTO_PRELOAD_FEED_MS;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Gate.AUTO_PULSE_GAP_MS;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Gate.AUTO_SHOOT_MS;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Intake.PULSE_MS;

// import com.pedropathing.follower.Follower;
// import com.pedropathing.ivy.CommandBuilder;
// import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
// import org.firstinspires.ftc.teamcode.subsystems.BallVision;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.HiveVision;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Led;
import org.firstinspires.ftc.teamcode.subsystems.Matchloader;
import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.util.MatchLog;
import org.psilynx.psikit.core.Logger;

// import java.util.ArrayList;
import org.firstinspires.ftc.teamcode.vision.HiveReader;

import java.util.List;

/**
 * Owns every subsystem so TeleOp and Auto build the robot the same way.
 * Commands that coordinate several subsystems (shooting, aiming at the hive) live here.
 */
public class Robot {
    public final Drivetrain drivebase;
    public final Intake intake;
    public final Gate gate;
    public final Matchloader matchloader;
    public final Launcher launcher;
    public final Led led;
    public final HiveVision hiveVision;
//     public final BallVision ballVision;

    /**
     * Aim and flywheel speed allow for the robot's motion (lead, AIM_LOOKAHEAD, the turret's tracking feedforward).
     * Auto turns it off: there the chassis rocking from the turret's own swing, projected AIM_LOOKAHEAD ahead, moved
     * the turret's target and kept it oscillating ±10° at the first shot (Auto log, Nov 14 14:14).
     */
    public boolean velocityCompensation = true;

    /** Hold the flywheel at this speed (ticks/sec) in enableFlywheel() instead of the shot's; 0: the shot's. Auto sets it. */
    public double fixedFlywheelSpeed = 0;

    private final List<LynxModule> hubs;
    private final Object pulseLock = new Object(); // a new pulse interrupts one still running
    private final Subsystem[] subsystems;

    public Robot(HardwareMap hardwareMap) {
        // Bulk reads: every encoder / velocity read in a loop comes from one read per hub, refreshed in update()
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        drivebase = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        matchloader = new Matchloader(hardwareMap);
        launcher = new Launcher(hardwareMap);
        led = new Led(hardwareMap, launcher);
        hiveVision = new HiveVision(hardwareMap); // off until an OpMode enables it
//         ballVision = new BallVision(hardwareMap, drivebase::getPose); // off until an OpMode enables it
        // The hive's tags correct the pose (RobotConstants.Localization); the Limelight turns with the turret
        hiveVision.fuseInto(drivebase.getLocalizer());

        // Hive vision first, so this loop aims at the cell it just read; ball vision after the drivetrain, so it has
        // this loop's pose; launcher before Led, so the light shows this loop's launcher state
//         subsystems = new Subsystem[]{hiveVision, drivebase, ballVision, intake, gate, matchloader, launcher, led};
        subsystems = new Subsystem[]{hiveVision, drivebase, intake, gate, matchloader, launcher, led}; // ARDUCAM DISABLED: no ballVision
    }

    // ---- Hive ----

    /**
     * Center of the opening of our hive's up cell, moved by where the Limelight last saw that cell's tags against where
     * the pose puts them (Vision.AIM_FROM_TAGS, HiveVision.aimTarget). For the turret's aim.
     */
    public Pose hiveTarget() {
        return hiveVision.aimTarget(hiveCell(), MatchState.hive);
    }

    /**
     * Center of the opening of our hive's up cell where the field constants put it, not moved by the Limelight. The
     * flywheel's speed comes from the distance to this (the odometry distance): the tags' correction made the LEFT
     * cell read about 7 in closer than it is, and its shots fell short (TeleOp logs, Nov 14).
     */
    public Pose hiveCell() {
        return MatchState.hive.cell(MatchState.alliance);
    }

    /** Inches from the turret pivot to the up cell, by odometry (hiveCell), as the flywheel uses it. */
    public double distanceToHive() {
        return launcher.distanceTo(drivebase.getPose(), hiveCell());
    }

    /** The operator says which cell is up. Hive vision gives a hand-set state a moment before it overrules it. */
    public Command setHive(Hive side) {
        return parallel(instant(() -> {
            MatchState.hive = side;
            hiveVision.manualSet();
            drivebase.getLocalizer().setHive(MatchState.alliance, side); // the tags' arm angle, for the pose
        }), led.flash());
    }

    /**
     * After a tip, the other cell is up. Like setHive, hive vision holds off a moment before overruling it: right after
     * a volley the camera still sees the hive as it was, mid-tip.
     */
    public Command flipHive() {
        return parallel(instant(() -> {
            MatchState.hive = MatchState.hive.flipped();
            hiveVision.manualSet();
            drivebase.getLocalizer().setHive(MatchState.alliance, MatchState.hive);
        }), led.flash());
    }

    /** Keep the turret on the hive's up cell, leading it while the robot moves. Runs until interrupted. */
    public Command aimAtHive() {
        return launcher.aimAt(drivebase::getPose, this::aimVelocity, this::hiveTarget);
    }

    /**
     * Flywheel speed follows the simulated shot into the hive's up cell, at the odometry distance (hiveCell, not the
     * Limelight's correction). Runs until launcher.idle().
     */
    public Command enableFlywheel() {
        if (fixedFlywheelSpeed > 0) return launcher.holdVelocity(() -> fixedFlywheelSpeed);
        return launcher.enableFlywheel(drivebase::getPose, this::aimVelocity, this::hiveCell);
    }

    /** The robot's velocity for aiming, or standing still when velocityCompensation is off. */
    private Velocity aimVelocity() {
        return velocityCompensation ? drivebase.getVelocity() : new Velocity(0, 0, 0);
    }

    // ---- Shooting ----

    /** Open the gate and run the intake: everything stored goes to the shooter. */
    public Command startShooting() {
        return parallel(gate.open(), intake.feed());
    }

    /** Close the gate and put the intake back in the driver's mode. */
    public Command stopShooting() {
        return parallel(gate.close(), intake.stopFeeding());
    }

    /**
     * Unjam, while held: the flywheel backward gently (open loop, UNJAM_FLYWHEEL_POWER), the gate open and the intake
     * outward (UNJAM_POWER), all at once, so a stuck ball backs out the front. Each one overrides what the driver set
     * without forgetting it: {@link #stopUnjam()} puts back the flywheel speed, the gate and the intake mode (still
     * shooting, if the driver still holds the trigger).
     */
    public Command startUnjam() {
        return parallel(launcher.unjam(true), gate.unjam(true), intake.unjam(true));
    }

    public Command stopUnjam() {
        return parallel(launcher.unjam(false), gate.unjam(false), intake.unjam(false));
    }

    /**
     * Pulse: the gate held open and the intake outward for PULSE_MS, then the intake in intake mode, left on. For
     * shaking a stuck ball loose while shooting. Requires neither the intake nor the gate, so the driver's own
     * commands (letting go of the trigger, toggles) don't cut it short; it always ends by putting both back, even
     * when interrupted.
     */
    public Command pulse() {
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    gate.setPulsing(true);
                    intake.startPulse();
                })
                .setDone(() -> timer.milliseconds() >= PULSE_MS)
                .setEnd(end -> {
                    gate.setPulsing(false);
                    intake.finishPulse();
                })
                .requiring(pulseLock);
    }

    /**
     * For Auto: wait until the flywheel, turret and hood are on target (max 2 s so a slow flywheel can't stall), then
     * empty the robot. Always fires, like the driver's trigger in TeleOp: it doesn't check that the shot table (or the
     * model) covers this distance, so a table that doesn't reach the auto's launch spots no longer skips its shots.
     * Every shot feeds for AUTO_SHOOT_MS with AUTO_PULSES {@link #pulse()}s (TeleOp's circle button) to shake the
     * balls loose: one as the gate opens, the next AUTO_PULSE_GAP_MS after each. The pulse leaves the intake in intake
     * mode, so it's still intaking after the shot.
     */
    public Command shoot() {
        return shoot(0);
    }

    /**
     * {@link #shoot()} for the preloads: the gate opens with the intake feeding in for AUTO_PRELOAD_FEED_MS before the
     * first pulse. Dec 12: with the intake still off from init, a pulse as the gate opened pushed the preloads back out
     * the front.
     */
    public Command shootPreloads() {
        return shoot((long) AUTO_PRELOAD_FEED_MS);
    }

    private Command shoot(long feedFirstMs) {
        return sequential(
                waitUntil(launcher::isAimedAndAtSpeed).raceWith(waitMs(2000)),
                startShooting(),
                // The gate stays open AUTO_SHOOT_MS; the pulses run inside it (after feeding in feedFirstMs)
                deadline(waitMs(AUTO_SHOOT_MS + feedFirstMs), sequential(waitMs(feedFirstMs), pulses())),
                stopShooting()
        );
    }

    /** AUTO_PULSES pulses, AUTO_PULSE_GAP_MS apart (start to start). */
    private Command pulses() {
        int count = Math.max(1, AUTO_PULSES);
        Command[] steps = new Command[2 * count - 1];
        for (int i = 0; i < count; i++) {
            steps[2 * i] = pulse();
            if (i < count - 1) steps[2 * i + 1] = waitMs(Math.max(0, AUTO_PULSE_GAP_MS - PULSE_MS));
        }
        return sequential(steps);
    }

    // ARDUCAM DISABLED: chasePollen and driveTo (driveTo was only used by the chase test and Solo Carry, and needs
    // PollenChase.roomToTurn and ballVision.half())
//     // ---- Pollen ----

//     /**
//      * Intake pollen the ball camera sees until there are maxBalls more in the robot, nothing is in view, or timeoutS
//      * runs out (see {@link PollenChase}). Needs ballVision enabled during init.
//      */
//     public Command chasePollen(int maxBalls, double timeoutS) {
//         return new PollenChase(this, maxBalls, timeoutS).command();
//     }

//     // ---- Driving ----

//     private static final double TURN_ROOM = Math.toRadians(30);

//     /**
//      * A path leg that, cut short (a race or a deadline ends it), holds where the robot is: Pedro's follow command
//      * otherwise leaves the follower driving the path while whatever comes next starts.
//      */
//     private static Command holdIfCut(Follower follower, CommandBuilder leg) {
//         return leg.setEnd(end -> {
//             if (end == EndCondition.INTERRUPTED) follower.hold(follower.pose());
//         });
//     }

//     /**
//      * From wherever the robot is when this starts, in straight lines to target, around the flowers and the hive's
//      * feet in the way (FieldRoutes), turning to target's heading on the way. With a turn of more than TURN_ROOM to make
//      * and something too close to turn by (nose to a wall or a flower, say), it backs out straight to room first.
//      */
//     public Command driveTo(Pose target) {
//         return lazy(() -> {
//             Follower follower = drivebase.getFollower();
//             List<Command> legs = new ArrayList<>();
//             Pose from = follower.pose();
//             Pose room = PollenChase.roomToTurn(from, ballVision.half());
//             double turn = Math.abs(Math.atan2(Math.sin(target.heading() - from.heading()),
//                     Math.cos(target.heading() - from.heading())));
//             if (turn > TURN_ROOM && Math.hypot(room.x() - from.x(), room.y() - from.y()) > 1) {
//                 legs.add(holdIfCut(follower, follow(follower, line(from, room).constant(from.heading()))));
//                 from = room;
//             }
//             for (double[] p : FieldRoutes.between(from, target, ballVision.half())) {
//                 Pose via = new Pose(p[0], p[1], target.heading());
//                 legs.add(holdIfCut(follower, follow(follower, line(from, via).linear(from, via))));
//                 from = via;
//             }
//             legs.add(holdIfCut(follower, follow(follower, line(from, target).linear(from, target))));
//             return sequential(legs.toArray(new Command[0]));
//         });
//     }

    // ---- Localization ----

    /** Snap the pose to a known spot, e.g. with the robot pushed into a corner. Takes a red-side pose. */
    public Command resetPose(Pose redPose) {
        return parallel(instant(() -> drivebase.setPose(MatchState.alliance.apply(redPose))), led.flash());
    }

    public void start() {
        for (Subsystem subsystem : subsystems) subsystem.start();
    }

    /**
     * The turret's angle read now, for init (before update() runs): refreshes the hubs' bulk reads first, or the
     * encoder would read the same cached value all init and its wrap count would miss the turret being turned by hand.
     */
    public double readTurretAngle() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        return launcher.readTurretAngle();
    }

    /** Refreshes the bulk-read cache, then updates every subsystem. Call once at the top of each loop. */
    public void update() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        for (Subsystem subsystem : subsystems) subsystem.update();
        // Where the turret and the robot were when this loop's pose was read: both from this loop's reads
        hiveVision.record(drivebase.getLocalizer().getLastUpdateTime(), launcher.getTurretAngle(), drivebase.getPose());
    }

    public void stop() {
        for (Subsystem subsystem : subsystems) subsystem.stop();
    }

    public void telemetry(Telemetry telemetry) {
        for (Subsystem subsystem : subsystems) subsystem.telemetry(telemetry);
    }

    /**
     * Records the robot's state for AdvantageScope (util/MatchLog), once per loop after the commands have run. Does
     * nothing on the robot unless RobotConstants.Logging.ENABLED. Poses are in AdvantageScope's frame (meters); angles
     * in degrees.
     */
    public void log(double loopMs) {
        if (!MatchLog.active()) return;
        Logger.recordOutput("Loop/ms", loopMs);
        Logger.recordOutput("Robot/alliance", MatchState.alliance);
        Logger.recordOutput("Robot/hive", MatchState.hive);

        Logger.recordOutput("Drive/pose", MatchLog.fieldPose(drivebase.getPose()));
        // What the Pinpoint alone says, and how the tags have moved the pose off it
        Logger.recordOutput("Drive/odometryPose", MatchLog.fieldPose(drivebase.getLocalizer().getOdometryPose()));
        PoseFilter filter = drivebase.getLocalizer().getFilter();
        Logger.recordOutput("Localization/sigmaInches", Math.hypot(filter.sigma(PoseFilter.X), filter.sigma(PoseFilter.Y)));
        Logger.recordOutput("Localization/sigmaHeadingDeg", Math.toDegrees(filter.sigma(PoseFilter.HEADING)));
        Logger.recordOutput("Localization/tagsUsed", filter.getUsed());
        Logger.recordOutput("Localization/tagsRejected", filter.getRejected());
        Logger.recordOutput("Localization/redArmDeg", Math.toDegrees(filter.arm(HiveTags.RED)));
        Logger.recordOutput("Localization/blueArmDeg", Math.toDegrees(filter.arm(HiveTags.BLUE)));
        AimCorrection aim = hiveVision.getAimCorrection();
        Logger.recordOutput("Aim/fromTags", aim.has(MatchState.hive));
        Logger.recordOutput("Aim/dx", aim.dx(MatchState.hive));
        Logger.recordOutput("Aim/dy", aim.dy(MatchState.hive));
        Logger.recordOutput("Aim/tags", aim.tags(MatchState.hive));
        Logger.recordOutput("Aim/skipped", aim.getRejected());
        Velocity velocity = drivebase.getVelocity();
        Logger.recordOutput("Drive/speed", Math.hypot(velocity.vx, velocity.vy));
        Logger.recordOutput("Drive/turnRateDeg", Math.toDegrees(velocity.omega));
        Logger.recordOutput("Drive/targetHeadingDeg", Math.toDegrees(drivebase.getTargetHeading()));
        Logger.recordOutput("Drive/headingSnap", drivebase.isSnapping());

        Logger.recordOutput("Launcher/status", launcher.getStatus());
        Logger.recordOutput("Launcher/flywheelTarget", launcher.getTargetVelocity());
        Logger.recordOutput("Launcher/flywheelActual", launcher.getFlywheelVelocity());
        Logger.recordOutput("Launcher/flywheelNudge", launcher.getVelocityNudge());
        Logger.recordOutput("Launcher/unjam", launcher.isUnjamming());
        Logger.recordOutput("Launcher/usingShotTable", launcher.isUsingShotTable());
        Logger.recordOutput("Launcher/tableDistance", launcher.getTableDistance());
        Logger.recordOutput("Launcher/flywheelPower", launcher.getFlywheelPower());
        Logger.recordOutput("Launcher/batteryVolts", launcher.getBatteryVolts());
        Logger.recordOutput("Launcher/ready", launcher.isReady());
        Logger.recordOutput("Turret/targetDeg", Math.toDegrees(launcher.getTurretTargetAngle()));
        Logger.recordOutput("Turret/actualDeg", Math.toDegrees(launcher.getTurretAngle()));
        Logger.recordOutput("Turret/onTarget", launcher.isTurretOnTarget());
        Logger.recordOutput("Turret/power", launcher.getTurretPower());
        Logger.recordOutput("Turret/encoderDeg", launcher.getEncoderDegrees());
        if (launcher.isTurretPositionMode()) {
            Logger.recordOutput("Turret/servoPosition", launcher.getTurretServoPosition());
            Logger.recordOutput("Turret/rewraps", launcher.getTurretRewraps());
        }
        Logger.recordOutput("Hood/targetDeg", Math.toDegrees(launcher.getHoodTarget()));
        Logger.recordOutput("Hood/estimateDeg", Math.toDegrees(launcher.getHoodAngle()));
        Logger.recordOutput("Hood/onTarget", launcher.isHoodOnTarget());
        Logger.recordOutput("Hood/compensating", launcher.isHoodCompensating());
        Logger.recordOutput("Hood/nudgeDeg", Math.toDegrees(launcher.getHoodNudge()));
        // The shot the turret and hood follow (the hood compensation's, when it has one), and the flywheel's plan
        ShotSolver.Shot plan = launcher.getShot();
        if (plan != null) Logger.recordOutput("Hood/planDeg", Math.toDegrees(plan.hoodAngle));
        ShotSolver.Shot shot = launcher.getAimShot();
        Logger.recordOutput("Shot/feasible", shot != null && shot.feasible);
        if (shot != null && shot.feasible) {
            Logger.recordOutput("Shot/exitSpeed", shot.exitSpeed);
            Logger.recordOutput("Shot/timeOfFlight", shot.timeOfFlight);
            Logger.recordOutput("Shot/distance", shot.distance);
            Logger.recordOutput("Shot/leadDeg", Math.toDegrees(shot.leadAngle));
            Logger.recordOutput("Shot/speedMarginPct", shot.speedTolerance / shot.exitSpeed * 100);
            Logger.recordOutput("Shot/aimMarginDeg", Math.toDegrees(shot.angleTolerance));
            Logger.recordOutput("Shot/hoodDeg", Math.toDegrees(shot.hoodAngle));
            Logger.recordOutput("Shot/hoodMarginDeg", Math.toDegrees(shot.hoodTolerance));
        }

        Logger.recordOutput("Intake/mode", intake.getMode());
        Logger.recordOutput("Intake/feeding", intake.isFeeding());
        Logger.recordOutput("Gate/open", gate.isOpen());
        Logger.recordOutput("Matchloader/down", matchloader.isDown());
        Logger.recordOutput("Vision/available", hiveVision.isAvailable());
        Logger.recordOutput("Vision/locked", hiveVision.isLocked());
        // Hive detection: what the camera reads, and how long since it saw each of our cells' tags
        Logger.recordOutput("Vision/status", hiveVision.status());
        HiveReader.Frame frame = hiveVision.getLastFrame();
        Logger.recordOutput("Vision/cameraSays", frame == null || frame.readings.isEmpty() ? "-"
                : frame.conflict ? "conflict" : String.valueOf(frame.up));
        Logger.recordOutput("Vision/leftTagsAgoS", Math.min(hiveVision.secondsSinceSeen(Hive.LEFT), 999));
        Logger.recordOutput("Vision/rightTagsAgoS", Math.min(hiveVision.secondsSinceSeen(Hive.RIGHT), 999));
        // ARDUCAM DISABLED: ball vision logging
//         Logger.recordOutput("BallVision/balls", ballVision.getBalls().size());
//         // What the chase works from: the pipeline's time per frame, and how old the newest frame is (both ms)
//         Logger.recordOutput("BallVision/pipelineMs", ballVision.getPipelineMs());
//         Logger.recordOutput("BallVision/frameAgeMs", (System.nanoTime() / 1e9 - ballVision.getFrameTime()) * 1000);
    }
}
