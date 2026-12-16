package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.ivy.Scheduler.schedule;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Drive.SLOW_MODE_SCALE;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Drive.TURN_MODE;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.RED_LEFT_CORNER;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.RED_RIGHT_CORNER;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.SHOOT_ON_THE_MOVE;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.VELOCITY_NUDGE_BIG;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Vision.HOLD_TO_LOCK_S;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Vision.LOCK_RUMBLE_MS;
import static org.firstinspires.ftc.teamcode.util.Html.*;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Hive;
import org.firstinspires.ftc.teamcode.core.MatchState;
import org.firstinspires.ftc.teamcode.core.Robot;
import org.firstinspires.ftc.teamcode.core.RobotConstants.Drive.TurnMode;
import org.firstinspires.ftc.teamcode.core.ShotSolver.Shot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.util.FieldDiagram;
import org.firstinspires.ftc.teamcode.util.HoldButton;
import org.firstinspires.ftc.teamcode.util.Html;
import org.firstinspires.ftc.teamcode.util.MatchLog;
import org.firstinspires.ftc.teamcode.util.PanelsDisplay;

/**
 * Gamepad 1 (driver):
 *   left stick      field-centric drive (stick forward = away from our driver station)
 *   right stick     point the intake that way (same frame); the robot holds that heading when let go.
 *                   With RobotConstants.Drive.TURN_MODE = RATE, right stick x sets the turn speed instead.
 *                   RATE_SNAP is RATE, plus: driving hard with the right stick centered and the robot within 10° of
 *                   the drive direction (nose or tail first) turns it onto that direction, for full mecanum speed.
 *                   The "TeleOp (Rate Snap)" and "TeleOp (Twin Stick)" OpModes (TeleOpRateSnap, TeleOpTwinStick)
 *                   always use RATE_SNAP / TWIN_STICK
 *   hold L2         slow mode (driving only; with RATE, turning too)
 *   triangle        toggle intake        cross   toggle outtake
 *   R1              flywheel on          L1      flywheel off
 *   hold R2         open the gate and feed the shooter
 *   square          toggle matchloader up / down
 *   circle          pulse: gate held open and intake out for Intake.PULSE_MS (0.1 s), then intake on and left on
 * Gamepad 2 (operator):
 *   square / circle during init: blue / red alliance (until pressed, the alliance Auto ran as)
 *   dpad left/right nudge turret         dpad up/down  nudge flywheel speed ±VELOCITY_NUDGE
 *   RB / LB         flywheel speed ±VELOCITY_NUDGE_BIG    RT / LT  hood steeper / flatter by HOOD_NUDGE
 *   left stick button  clear the speed, hood and turret nudges
 *   triangle        shot table / MANUAL shot (fixed MANUAL_FLYWHEEL_SPEED and hood; turret still aims)
 *   hold cross      unjam: flywheel backward gently, gate open, intake outward; let go and all three go back
 *   square / circle tap: hive LEFT / RIGHT cell is up (the Limelight keeps checking it)
 *                   hold 1 s: set that cell and lock / unlock automatic hive detection (short rumble)
 *   share / options reset pose: robot pushed into our LEFT / RIGHT corner, back to the alliance wall.
 *                   Also works during init (applied at start, replacing Auto's pose)
 */
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "Competition")
public class TeleOp extends OpMode {
    private Robot robot;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime clock = new ElapsedTime();
    private final HoldButton leftCellButton = new HoldButton(HOLD_TO_LOCK_S);
    private final HoldButton rightCellButton = new HoldButton(HOLD_TO_LOCK_S);
    /** Red-side corner the operator picked during init, or null. */
    private Pose initCorner = null;
    private boolean started = false;
    private PanelsDisplay panelsDisplay;
    // Gamepad 1 going quiet (watchGamepad): its last timestamp, when it changed (ms on clock), and the longest gap.
    // The slowest loop since the last change, and in the longest gap: a gap that's one slow loop is the robot stalling
    private long padStamp;
    private boolean padMoving;
    private double padChangedMs = Double.NaN, longestPadGapMs, longestPadGapAtS;
    private double lastLoopMs = Double.NaN, slowestLoopSincePadMs, longestPadGapLoopMs;
    private int padGaps;

    @Override
    public void init() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        Scheduler.reset();
        MatchLog.start("TeleOp");

        robot = new Robot(hardwareMap);
        robot.hiveVision.setEnabled(true);
        panelsDisplay = new PanelsDisplay();
        // Pick up where Auto left off. Without an Auto run the robot starts at the origin with the turret
        // forward; push it into a corner and use share / options (during init or after start) to localize.
        if (MatchState.pose != null) {
            robot.drivebase.setPose(MatchState.pose);
            robot.launcher.setCurrentTurretAngle(MatchState.turretAngle);
        }
    }

    @Override
    public void init_loop() {
        // Keeps the turret encoder's wrap count going while the turret might be turned by hand
        telemetry.addLine(String.format("Turret reads %.0f° (check it points there)",
                Math.toDegrees(robot.readTurretAngle())));
        MatchState.selectAlliance(gamepad2, 2, telemetry);
        // Only remembered here: the alliance can still change, so the corner is turned into a pose at start
        if (gamepad2.shareWasPressed()) initCorner = RED_LEFT_CORNER;
        if (gamepad2.optionsWasPressed()) initCorner = RED_RIGHT_CORNER;
        telemetry.addData("Hive", MatchState.hive);
        telemetry.addData("Start pose", startPoseText() + "   (gamepad 2 share / options = LEFT / RIGHT corner)");
        telemetry.update();
    }

    private String startPoseText() {
        if (initCorner != null) return (initCorner == RED_LEFT_CORNER ? "LEFT" : "RIGHT") + " corner";
        if (MatchState.pose != null) return "from Auto " + MatchState.pose;
        return "none (Auto didn't run)";
    }

    @Override
    public void start() {
        if (initCorner != null) robot.drivebase.setPose(MatchState.alliance.apply(initCorner));
        robot.start();
        started = true;
        // Stick forward points away from our driver station: +x for red, -x for blue
        double headingOffset = MatchState.alliance == Alliance.BLUE ? Math.PI : 0;
        // Always-on commands, running for the whole match
        schedule(drive(headingOffset), robot.aimAtHive());
        loopTimer.reset();
    }

    /** How the right stick turns the robot: RobotConstants.Drive.TURN_MODE, unless a subclass fixes it. */
    protected TurnMode turnMode() {
        return TURN_MODE;
    }

    /** The driver's always-on drive command, for turnMode(). */
    private Command drive(double headingOffset) {
        switch (turnMode()) {
            case TWIN_STICK:
                return robot.drivebase.driveTwinStick(
                        () -> -gamepad1.left_stick_y * driveScale(),
                        () -> -gamepad1.left_stick_x * driveScale(),
                        () -> -gamepad1.right_stick_y,
                        () -> -gamepad1.right_stick_x,
                        headingOffset);
            case RATE_SNAP:
                return robot.drivebase.driveRateSnap(
                        () -> -gamepad1.left_stick_y * driveScale(),
                        () -> -gamepad1.left_stick_x * driveScale(),
                        () -> -gamepad1.right_stick_x * driveScale(),
                        headingOffset);
            default:
                return robot.drivebase.driveFieldCentric(
                        () -> -gamepad1.left_stick_y * driveScale(),
                        () -> -gamepad1.left_stick_x * driveScale(),
                        () -> -gamepad1.right_stick_x * driveScale(),
                        headingOffset);
        }
    }

    @Override
    public void loop() {
        MatchLog.beginLoop();
        watchGamepad();
        bindControls();

        robot.update();
        Scheduler.execute();

        showTelemetry();
        MatchLog.endLoop();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        robot.stop();
        MatchLog.stop();
        // This match's Auto pose is used up; a later TeleOp without Auto must not start from it.
        // Not after an init-only stop: re-initializing TeleOp still needs it.
        if (started) {
            MatchState.pose = null;
            MatchState.turretAngle = 0;
        }
    }

    /** Slow mode while LT is held, and while shooting (RT) so the robot stays steady for the shot. */
    private double driveScale() {
        return gamepad1.left_trigger > 0.5 || robot.intake.isFeeding() ? SLOW_MODE_SCALE : 1.0;
    }

    /** Button presses schedule commands. */
    private void bindControls() {
        // ---- Gamepad 1: driver ----
        if (gamepad1.triangleWasPressed()) schedule(robot.intake.toggleIntake());
        if (gamepad1.crossWasPressed()) schedule(robot.intake.toggleOuttake());

        if (gamepad1.squareWasPressed()) schedule(robot.matchloader.toggle());
        if (gamepad1.circleWasPressed()) schedule(robot.pulse());

        if (gamepad1.rightBumperWasPressed()) schedule(robot.enableFlywheel());
        if (gamepad1.leftBumperWasPressed()) schedule(robot.launcher.idle());

        if (gamepad1.rightTriggerWasPressed()) schedule(robot.startShooting());
        if (gamepad1.rightTriggerWasReleased()) schedule(robot.stopShooting());

        // ---- Gamepad 2: operator (manual corrections) ----
        if (gamepad2.dpadLeftWasPressed()) schedule(robot.launcher.nudgeTurret(+1));
        if (gamepad2.dpadRightWasPressed()) schedule(robot.launcher.nudgeTurret(-1));
        if (gamepad2.dpadUpWasPressed()) schedule(robot.launcher.nudgeVelocity(+1));
        if (gamepad2.dpadDownWasPressed()) schedule(robot.launcher.nudgeVelocity(-1));
        if (gamepad2.rightBumperWasPressed()) schedule(robot.launcher.nudgeVelocityBy(+VELOCITY_NUDGE_BIG));
        if (gamepad2.leftBumperWasPressed()) schedule(robot.launcher.nudgeVelocityBy(-VELOCITY_NUDGE_BIG));
        if (gamepad2.rightTriggerWasPressed()) schedule(robot.launcher.nudgeHood(+1));
        if (gamepad2.leftTriggerWasPressed()) schedule(robot.launcher.nudgeHood(-1));
        if (gamepad2.leftStickButtonWasPressed()) schedule(robot.launcher.clearNudges());
        // Shot table <-> manual shot (MANUAL_FLYWHEEL_SPEED, MANUAL_HOOD_FROM_VERTICAL_DEG); the turret keeps aiming
        if (gamepad2.triangleWasPressed()) schedule(robot.launcher.toggleManualShot());

        if (gamepad2.crossWasPressed()) schedule(robot.startUnjam());
        if (gamepad2.crossWasReleased()) schedule(robot.stopUnjam());

        hiveButton(leftCellButton.update(gamepad2.square, clock.seconds()), Hive.LEFT);
        hiveButton(rightCellButton.update(gamepad2.circle, clock.seconds()), Hive.RIGHT);

        if (gamepad2.shareWasPressed()) schedule(robot.resetPose(RED_LEFT_CORNER));
        if (gamepad2.optionsWasPressed()) schedule(robot.resetPose(RED_RIGHT_CORNER));
    }

    /** Tap: that cell is up. Hold: that cell is up, and lock or unlock automatic hive detection. */
    private void hiveButton(HoldButton.Event event, Hive side) {
        if (event == HoldButton.Event.NONE) return;
        schedule(robot.setHive(side));
        if (event == HoldButton.Event.HOLD) {
            schedule(robot.hiveVision.toggleLock());
            gamepad2.rumble(LOCK_RUMBLE_MS);
        }
    }

    private static final int PAD_GAP_MS = 200;

    /**
     * Times how long gamepad 1's data goes without changing while the driver was using it. Its timestamp only moves
     * when the driver station sees an input change, so a gap counts only if, at its last update, a stick or trigger
     * was off rest and none was pinned at its limit (a still or pinned stick stops the timestamp too). A stick is
     * pinned when pushed to its rim in any direction, not just along an axis: diagonal driving and twin-stick aiming
     * hold it there. A long gap while loops kept running means the driver station stopped sending: the gamepad, its
     * USB, or the Wi-Fi. A gap that is mostly one slow loop is this OpMode stalling, not the driver station.
     * Each gap over PAD_GAP_MS also goes to the robot controller log (tag PadGap) to line up with the SDK's own lines.
     */
    private void watchGamepad() {
        // Through a local: tools/ControlLayout follows gamepad1 and Gamepad parameters, and would draw these as controls
        Gamepad pad = gamepad1;
        double now = clock.milliseconds();
        if (!Double.isNaN(lastLoopMs)) slowestLoopSincePadMs = Math.max(slowestLoopSincePadMs, now - lastLoopMs);
        lastLoopMs = now;
        if (pad.timestamp == padStamp && !Double.isNaN(padChangedMs)) return;
        double gap = now - padChangedMs;
        if (padMoving && gap > longestPadGapMs) {
            longestPadGapMs = gap;
            longestPadGapAtS = clock.seconds();
            longestPadGapLoopMs = slowestLoopSincePadMs;
        }
        if (padMoving && gap > PAD_GAP_MS) {
            padGaps++;
            RobotLog.ii("PadGap", "gamepad 1 quiet %.0f ms, ended %.1f s after init, slowest loop in it %.0f ms",
                    gap, clock.seconds(), slowestLoopSincePadMs);
        }
        padStamp = pad.timestamp;
        padChangedMs = now;
        slowestLoopSincePadMs = 0;
        boolean pinned = Math.hypot(pad.left_stick_x, pad.left_stick_y) >= 0.9
                || Math.hypot(pad.right_stick_x, pad.right_stick_y) >= 0.9
                || pad.left_trigger >= 0.98 || pad.right_trigger >= 0.98;
        padMoving = !pad.atRest() && !pinned;
    }

    /**
     * Three tiers, most important first:
     * 1. the field diagram, then what the drivers need mid-match under it,
     * 2. numbers, one per line (side by side they wrap on the Driver Hub),
     * 3. every subsystem's own telemetry.
     * tools/telemetry-preview.html draws this layout in a browser; keep it in step.
     */
    private void showTelemetry() {
        Launcher launcher = robot.launcher;
        Shot shot = launcher.getAimShot();
        Pose pose = robot.drivebase.getPose();
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        // ---- 1. Field + what the drivers need mid-match ----
        for (String row : FieldDiagram.draw(pose, MatchState.alliance, MatchState.hive)) telemetry.addLine(mono(row));
        telemetry.addLine(reachLine(launcher, shot));
        telemetry.addLine(flywheelLine(launcher));
        telemetry.addLine(turretLine(launcher));
        telemetry.addLine(hoodLine(launcher));
        telemetry.addLine(launcher.shotModeSummary()); // TABLE or MANUAL (gamepad 2 triangle)
        telemetry.addLine("Alliance " + Html.alliance(MatchState.alliance));
        telemetry.addLine("Hive " + bold(color(MatchState.hive.toString(), MatchState.hive == Hive.LEFT ? PINK : CYAN)) + " " + hiveVisionWord());
        telemetry.addLine("Intake " + intakeWord(robot.intake.getMode()) + (robot.intake.isUnjamming()
                ? " " + bold(color("(unjam)", RED)) : robot.intake.isPulsing() ? " " + bold(color("(pulse)", YELLOW))
                : robot.intake.isFeeding() ? " (feeding)" : ""));
        telemetry.addLine("Gate " + (robot.gate.isOpen() ? bold(color("open", GREEN)) : bold(color("closed", GRAY))));
        telemetry.addLine("Matchloader " + (robot.matchloader.isDown() ? bold(color("down", GREEN)) : bold(color("up", GRAY))));

        // ---- 2. Numbers ----
        if (shot != null && shot.feasible) {
            telemetry.addLine(String.format("Ball speed %.0f in/s", shot.exitSpeed));
            telemetry.addLine(String.format("Flight time %.2f s", shot.timeOfFlight));
            // How far flywheel speed and turret angle can be off and the ball still goes in
            telemetry.addLine(String.format("Speed margin ±%.1f%%", shot.speedTolerance / shot.exitSpeed * 100));
            telemetry.addLine(String.format("Hood margin ±%.1f°", Math.toDegrees(shot.hoodTolerance)));
            telemetry.addLine(String.format("Aim margin ±%.1f°", Math.toDegrees(shot.angleTolerance)));
            // How far off the hive the turret points to make up for the robot's motion
            telemetry.addLine(String.format("Aim ahead %+.1f°", Math.toDegrees(shot.leadAngle)));
        }
        String heading = turnMode() == TurnMode.TWIN_STICK || robot.drivebase.isSnapping()
                // Where the robot is pointing → where the driver asked it to point (or the snap is turning it to)
                ? String.format("Heading %.0f° → %.0f°", Math.toDegrees(Angle.normalizeSigned(pose.heading())),
                        Math.toDegrees(robot.drivebase.getTargetHeading()))
                : String.format("Heading %.0f°", Math.toDegrees(pose.heading()));
        telemetry.addLine(String.format("Pose %.1f, %.1f", pose.x(), pose.y()));
        telemetry.addLine(heading);
        telemetry.addLine(String.format("Loop %.1f ms %.0f Hz", loopMs, 1000 / loopMs));
        telemetry.addLine(String.format("Gamepad 1 updated %.0f ms ago (stamp %d)", clock.milliseconds() - padChangedMs, padStamp));
        telemetry.addLine(String.format("Gamepad 1 longest gap %.0f ms at %.1f s, slowest loop in it %.0f ms (%d over %d ms)",
                longestPadGapMs, longestPadGapAtS, longestPadGapLoopMs, padGaps, PAD_GAP_MS));
        telemetry.addLine("Follower " + robot.drivebase.getFollower().mode());

        // ---- 3. Everything else ----
        telemetry.addLine(color("──── details ────", GRAY));
        robot.telemetry(telemetry);
        telemetry.update();

        panelsDisplay.update(robot, loopMs);
        robot.log(loopMs);
    }

    private static String nudge(double value, String unit) {
        return value != 0 ? String.format(" (%+.0f%s)", value, unit) : "";
    }

    /**
     * Whether the ball can get into the hive from here: inside the shot table's range when the flywheel uses it,
     * else the simulated shot (on the move, if SHOOT_ON_THE_MOVE).
     */
    private static String reachLine(Launcher launcher, Shot shot) {
        String label = (SHOOT_ON_THE_MOVE ? "SOTM " : "Shot (standing) ") + (launcher.isUsingShotTable() ? "[table] " : "");
        if (shot == null) return label + color("not aiming", GRAY);
        String verdict = launcher.hasShot() ? bold(color("can reach", GREEN)) : bold(color("can't reach", RED));
        double distance = launcher.isUsingShotTable() ? launcher.getTableDistance() : shot.distance;
        return label + verdict + String.format(" %.0f in", distance);
    }

    private String hiveVisionWord() {
        String status = robot.hiveVision.status();
        switch (status) {
            case "auto": return color("auto", GREEN);
            case "AUTO HIVE OFF": return bold(color(status, YELLOW));
            default: return color(status, GRAY);
        }
    }

    private static String intakeWord(Intake.Mode mode) {
        switch (mode) {
            case INTAKE: return bold(color("in", GREEN));
            case OUTTAKE: return bold(color("out", YELLOW));
            default: return bold(color("off", GRAY));
        }
    }

    private static String flywheelLine(Launcher launcher) {
        if (launcher.isUnjamming()) return "Flywheel " + bold(color("UNJAM (reverse)", RED));
        if (!launcher.isSpinning()) return "Flywheel " + color("off", GRAY);
        double actual = launcher.getFlywheelVelocity();
        double target = launcher.getTargetVelocity();
        String word;
        if (launcher.isFlywheelAtSpeed()) word = bold(color("ok", GREEN));
        else if (actual < target) word = bold(color("low", YELLOW));
        else word = bold(color("high", RED));
        return String.format("Flywheel %.0f/%.0f ", actual, target) + word + nudge(launcher.getVelocityNudge(), "");
    }

    /** Where the hood is (estimated) → where it's going, and whether it's following the flywheel's real speed. */
    private static String hoodLine(Launcher launcher) {
        String word = launcher.isHoodOnTarget() ? bold(color("ok", GREEN)) : bold(color("moving", YELLOW));
        String mode = launcher.isHoodCompensating() ? color(" comp", CYAN) : "";
        return String.format("Hood %.0f°/%.0f° ", Math.toDegrees(launcher.getHoodAngle()),
                Math.toDegrees(launcher.getHoodTarget())) + word + mode
                + nudge(Math.toDegrees(launcher.getHoodNudge()), "°");
    }

    private static String turretLine(Launcher launcher) {
        String word = launcher.isTurretOnTarget() ? bold(color("ok", GREEN)) : bold(color("turning", YELLOW));
        return String.format("Turret %+.0f°/%+.0f° ", Math.toDegrees(launcher.getTurretAngle()),
                Math.toDegrees(launcher.getTurretTargetAngle()))
                + word + nudge(Math.toDegrees(launcher.getTurretNudge()), "°");
    }
}
