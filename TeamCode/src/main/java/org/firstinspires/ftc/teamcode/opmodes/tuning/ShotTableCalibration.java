package org.firstinspires.ftc.teamcode.opmodes.tuning;

import static com.pedropathing.ivy.Scheduler.schedule;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Drive.SLOW_MODE_SCALE;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.RED_LEFT_CORNER;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.RED_RIGHT_CORNER;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Hive;
import org.firstinspires.ftc.teamcode.core.MatchState;
import org.firstinspires.ftc.teamcode.core.Robot;
import org.firstinspires.ftc.teamcode.core.RobotConstants;
import org.firstinspires.ftc.teamcode.core.ShotSolver;
import org.firstinspires.ftc.teamcode.core.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.util.HoldButton;
import org.firstinspires.ftc.teamcode.util.PanelsDisplay;

import java.util.ArrayList;
import java.util.List;

/**
 * Fill the shot table (core.ShotTable): the flywheel speed and hood that score from each distance. No model involved:
 * you set the speed and the hood by hand, and one button saves the robot's pose, the speed and the hood together.
 *
 * <p>Localize first (gamepad 2 share / options with the robot pushed into a corner, during init or after start), and
 * check the robot sits in the right place on Panels' Field tab. Hive vision picks the up cell like in TeleOp; the
 * turret aims at it. Then for each spot:
 * 1. Drive there and stop. Flywheel on (gamepad 1 RB). It starts at the table's speed and hood for this distance if
 *    there are some (gamepad 2 left stick button jumps back to them), else the last ones you used. Before the hood is
 *    first set by hand it sits at the shot model's planned angle.
 * 2. Shoot (hold gamepad 1 RT) and change the speed (gamepad 2 dpad up / down small steps, RB / LB big steps) and the
 *    hood (gamepad 2 RT steeper / LT flatter) until balls go through the middle of the opening.
 * 3. Gamepad 2 cross saves the pose, speed and hood. Every save is kept, even at the same distance as another: saves within
 *    SHOT_TABLE_MERGE inches of each other are averaged when looking up, so several per spot smooth out the noise.
 * Gamepad 2 triangle undoes this run's last save (with none left, deletes the entry nearest the robot's current
 * distance); hold it to clear the whole table.
 *
 * Hold gamepad 2 right stick button to throw away the robot's table and go back to the repo's copy.
 *
 * <p>Every change is written to /sdcard/FIRST/data/shot_table.csv at once, and TeleOp and Auto use it from their next
 * init: no redeploy. TeleOp uses the table's speed and hood with RobotConstants.Launcher.USE_SHOT_TABLE on. Once any
 * entry has a hood, the entries saved without one (before the hood was recorded) are no longer used: re-save those
 * distances, or clear the table (hold gamepad 2 triangle) and start over. Cover from the closest shot you'll take to the farthest, every 6 to 12 in, and closer together
 * where the speed changes fast. To get it into the repo, copy the robot's file to
 * TeamCode/src/main/assets/shot_table.csv (see core.ShotTable) and commit it.
 *
 * <p>Gamepad 1 drives like TeleOp (left stick field-centric, right stick x turns, hold LT slow), triangle / cross
 * toggle intake / outtake. Gamepad 2 dpad left / right nudge the turret, square / circle pick the LEFT / RIGHT cell.
 * Alliance at init: gamepad 1 X / B.
 */
@Configurable
@TeleOp(name = "Shot Table Calibration", group = "Tuning")
public class ShotTableCalibration extends OpMode {
    public static double smallStep = 10;             // ticks/sec per dpad press
    public static double bigStep = 50;               // ticks/sec per bumper press
    public static double hoodStepDeg = 1;            // hood degrees per gamepad 2 trigger press
    public static double startVelocity = 1600;       // ticks/sec when the table has nothing yet
    // Saving needs the robot standing still: the table is for standing shots
    public static double stillSpeed = 2;              // in/s
    public static double stillTurnDegPerSec = 5;
    // The flywheel has to be this close to the speed you set, so the save is what the balls actually saw
    public static double atSpeedTolerance = 40;       // ticks/sec

    // Static so the speed and hood survive stopping and re-running the OpMode
    private static double velocity = Double.NaN;
    private static double hood = Double.NaN; // launch angle (radians) set by hand; NaN: the model's plan

    private Robot robot;
    private TelemetryManager panels;
    private PanelsDisplay panelsDisplay; // Field tab only
    private final HoldButton deleteButton = new HoldButton(1.5);
    private final HoldButton revertButton = new HoldButton(1.5);
    private final List<ShotTable.Entry> savedThisRun = new ArrayList<>(); // for undo, newest last
    private String message = "";
    /** Red-side corner picked during init, or null. Turned into a pose at start, once the alliance is final. */
    private Pose initCorner = null;

    @Override
    public void init() {
        Scheduler.reset();

        robot = new Robot(hardwareMap);
        robot.hiveVision.setEnabled(true); // the up cell, like TeleOp
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        panelsDisplay = new PanelsDisplay();
        ShotTable.reload(); // pick up a hand-edited file
        if (MatchState.pose != null) {
            robot.drivebase.setPose(MatchState.pose);
            robot.launcher.setCurrentTurretAngle(MatchState.turretAngle);
        }
    }

    @Override
    public void init_loop() {
        MatchState.selectAlliance(gamepad1, 1, telemetry);
        if (gamepad2.shareWasPressed()) initCorner = RED_LEFT_CORNER;
        if (gamepad2.optionsWasPressed()) initCorner = RED_RIGHT_CORNER;
        telemetry.addData("Shot table", ShotTable.getSource());
        telemetry.addData("Start pose", (initCorner == null ? "none"
                : initCorner == RED_LEFT_CORNER ? "LEFT corner" : "RIGHT corner")
                + "   (gamepad 2 share / options, now or after start)");
        telemetry.addLine("Turret must face forward at init");
        telemetry.update();
    }

    @Override
    public void start() {
        if (initCorner != null) robot.drivebase.setPose(MatchState.alliance.apply(initCorner));
        robot.start();
        double headingOffset = MatchState.alliance == Alliance.BLUE ? Math.PI : 0;
        schedule(
                robot.drivebase.driveFieldCentric(
                        () -> -gamepad1.left_stick_y * driveScale(),
                        () -> -gamepad1.left_stick_x * driveScale(),
                        () -> -gamepad1.right_stick_x * driveScale(),
                        headingOffset),
                // Standing shots: the turret points straight at the cell
                robot.launcher.aimAt(robot.drivebase::getPose, Velocity::zero, robot::hiveTarget)
        );
    }

    @Override
    public void loop() {
        bindControls();

        robot.update();
        Scheduler.execute();

        showTelemetry();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        robot.stop();
    }

    private double driveScale() {
        return gamepad1.left_trigger > 0.5 ? SLOW_MODE_SCALE : 1.0;
    }

    /** The table's speed for where the robot is now, or NaN if the table is empty. */
    private double tableVelocityHere() {
        return ShotTable.velocityAt(robot.distanceToHive());
    }

    /** The table's hood (launch angle) for where the robot is now, or NaN if no entry has a hood. */
    private double tableHoodHere() {
        double position = ShotTable.hoodAt(robot.distanceToHive());
        return Double.isNaN(position) ? Double.NaN : Launcher.hoodAngleAt(position);
    }

    private void changeHood(double byDeg) {
        if (Double.isNaN(hood)) hood = robot.launcher.getHoodTarget();
        hood = ShotSolver.clampHood(hood + Math.toRadians(byDeg));
    }

    private void bindControls() {
        // ---- Gamepad 1: same as TeleOp ----
        if (gamepad1.triangleWasPressed()) schedule(robot.intake.toggleIntake());
        if (gamepad1.crossWasPressed()) schedule(robot.intake.toggleOuttake());

        if (gamepad1.rightBumperWasPressed()) {
            double fromTable = tableVelocityHere();
            if (!Double.isNaN(fromTable)) velocity = Math.round(fromTable);
            else if (Double.isNaN(velocity)) velocity = startVelocity;
            double hoodFromTable = tableHoodHere();
            if (!Double.isNaN(hoodFromTable)) hood = hoodFromTable;
            schedule(robot.launcher.holdVelocity(() -> velocity));
        }
        if (gamepad1.leftBumperWasPressed()) schedule(robot.launcher.idle());

        if (gamepad1.rightTriggerWasPressed()) schedule(robot.startShooting());
        if (gamepad1.rightTriggerWasReleased()) schedule(robot.stopShooting());

        // ---- Gamepad 2: speed, aim, saving ----
        if (gamepad2.dpadUpWasPressed()) changeVelocity(+smallStep);
        if (gamepad2.dpadDownWasPressed()) changeVelocity(-smallStep);
        if (gamepad2.rightBumperWasPressed()) changeVelocity(+bigStep);
        if (gamepad2.leftBumperWasPressed()) changeVelocity(-bigStep);
        if (gamepad2.rightTriggerWasPressed()) changeHood(+hoodStepDeg);
        if (gamepad2.leftTriggerWasPressed()) changeHood(-hoodStepDeg);
        if (gamepad2.leftStickButtonWasPressed()) {
            double fromTable = tableVelocityHere();
            if (Double.isNaN(fromTable)) {
                message = "Table is empty: nothing to jump to";
            } else {
                velocity = Math.round(fromTable);
                double hoodFromTable = tableHoodHere();
                if (!Double.isNaN(hoodFromTable)) hood = hoodFromTable;
                message = Double.isNaN(hoodFromTable)
                        ? String.format("Speed set to the table's %.0f (the table has no hood)", velocity)
                        : String.format("Speed and hood set to the table's %.0f, %.1f°", velocity,
                                Math.toDegrees(hood));
            }
        }
        robot.launcher.setHoodOverride(hood); // NaN: the model's plan

        if (gamepad2.dpadLeftWasPressed()) schedule(robot.launcher.nudgeTurret(+1));
        if (gamepad2.dpadRightWasPressed()) schedule(robot.launcher.nudgeTurret(-1));

        if (gamepad2.squareWasPressed()) schedule(robot.setHive(Hive.LEFT));
        if (gamepad2.circleWasPressed()) schedule(robot.setHive(Hive.RIGHT));

        if (gamepad2.shareWasPressed()) schedule(robot.resetPose(RED_LEFT_CORNER));
        if (gamepad2.optionsWasPressed()) schedule(robot.resetPose(RED_RIGHT_CORNER));

        if (gamepad2.crossWasPressed()) save();
        switch (deleteButton.update(gamepad2.triangle, getRuntime())) {
            case TAP:
                // Undo this run's saves newest first; with none left, the entry nearest where the robot is
                ShotTable.Entry removed = null;
                while (!savedThisRun.isEmpty() && removed == null) {
                    ShotTable.Entry last = savedThisRun.remove(savedThisRun.size() - 1);
                    if (ShotTable.remove(last)) removed = last;
                }
                if (removed == null) removed = ShotTable.removeNearest(robot.distanceToHive());
                message = removed == null ? "Table is already empty"
                        : String.format("Deleted %.1f in → %.0f ticks/s", removed.distance, removed.velocity);
                break;
            case HOLD:
                ShotTable.clear();
                message = "Cleared the whole table";
                break;
            default:
                break;
        }
        if (revertButton.update(gamepad2.right_stick_button, getRuntime()) == HoldButton.Event.HOLD) {
            ShotTable.revertToRepoCopy();
            message = "Back to the repo's table: " + ShotTable.getSource();
        }
    }

    private void changeVelocity(double by) {
        if (Double.isNaN(velocity)) velocity = startVelocity;
        velocity = Range.clip(velocity + by, 0, RobotConstants.Launcher.FLYWHEEL_MAX_VELOCITY);
    }

    /** Why this spot can't be saved right now, or null if it can. */
    private String cantSave() {
        if (!robot.launcher.isSpinning()) return "flywheel is off (gamepad 1 RB)";
        Velocity v = robot.drivebase.getVelocity();
        if (Math.hypot(v.vx, v.vy) > stillSpeed || Math.abs(v.omega) > Math.toRadians(stillTurnDegPerSec)) {
            return "robot is moving";
        }
        if (Math.abs(robot.launcher.getFlywheelVelocity() - robot.launcher.getTargetVelocity()) > atSpeedTolerance) {
            return "flywheel not at speed yet";
        }
        if (Math.abs(robot.launcher.getHoodTarget() - robot.launcher.getHoodAngle()) > Math.toRadians(0.5)) {
            return "hood still moving";
        }
        return null;
    }

    private void save() {
        String reason = cantSave();
        if (reason != null) {
            message = "Not saved: " + reason;
            return;
        }
        Pose pose = robot.drivebase.getPose();
        double distance = robot.distanceToHive();
        double ticks = robot.launcher.getTargetVelocity();
        double hoodAngle = robot.launcher.getHoodTarget();
        ShotTable.Entry entry = new ShotTable.Entry(distance, ticks, Launcher.hoodPosition(hoodAngle), pose.x(),
                pose.y(), pose.heading(), MatchState.alliance.toString(), MatchState.hive.toString());
        ShotTable.add(entry);
        savedThisRun.add(entry);
        message = String.format("Saved %.1f in → %.0f ticks/s, hood %.1f°  [%s]", distance, ticks,
                Math.toDegrees(hoodAngle), ShotTable.getSource());
    }

    private void showTelemetry() {
        Pose pose = robot.drivebase.getPose();
        double distance = robot.distanceToHive();
        double fromTable = ShotTable.velocityAt(distance);
        double hoodFromTable = ShotTable.hoodAt(distance);

        panels.addLine("== SHOT TABLE CALIBRATION ==");
        panels.addLine("G1: drive, RB/LB flywheel on/off, hold RT shoot. G2: dpad up/down ±" + (int) smallStep
                + ", RB/LB ±" + (int) bigStep + ", RT/LT hood ±" + hoodStepDeg + "°, L-stick = table speed + hood,"
                + " cross save, triangle undo (hold: clear all)");
        panels.addData("Alliance / cell", MatchState.alliance + " / " + MatchState.hive + "   (G2 square / circle)");
        panels.addData("Pose", String.format("%.1f, %.1f, %.0f°", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        panels.addData("Distance (in)", String.format("%.1f", distance));
        panels.addData("Flywheel set / actual", String.format("%.0f / %.0f",
                robot.launcher.getTargetVelocity(), robot.launcher.getFlywheelVelocity()));
        panels.addData("Hood set / estimate", String.format("%.1f° / %.1f°   servo %.3f   %s",
                Math.toDegrees(robot.launcher.getHoodTarget()), Math.toDegrees(robot.launcher.getHoodAngle()),
                Launcher.hoodPosition(robot.launcher.getHoodTarget()),
                Double.isNaN(hood) ? "(model's plan: G2 RT/LT to set)" : "(by hand)"));
        panels.addData("Table says here", Double.isNaN(fromTable) ? "(empty)"
                : String.format("%.0f%s%s", fromTable,
                        Double.isNaN(hoodFromTable) ? ", no hood"
                                : String.format(", hood %.1f°", Math.toDegrees(Launcher.hoodAngleAt(hoodFromTable))),
                        ShotTable.covers(distance) ? "" : " (out of range)"));
        String reason = cantSave();
        panels.addData("Save (G2 cross)", reason == null ? "ready" : reason);
        if (!message.isEmpty()) panels.addLine(message);

        List<ShotTable.Entry> entries = ShotTable.getEntries();
        panels.addLine("");
        panels.addLine(String.format("== TABLE: %d entries, %s ==", entries.size(), ShotTable.getSource()));
        for (ShotTable.Entry e : entries) {
            panels.addLine(String.format("%.1f in   %.0f ticks/s   %s   (pose %.0f, %.0f, %.0f°  %s %s)", e.distance,
                    e.velocity, hoodText(e.hood), e.x, e.y, Math.toDegrees(e.heading), e.alliance, e.hive));
        }
        List<double[]> curve = ShotTable.getCurve();
        if (ShotTable.hasHood() && entries.stream().anyMatch(e -> !e.hasHood())) {
            panels.addLine("Entries with no hood are not used");
        }
        if (curve.size() < entries.size()) {
            panels.addLine(String.format("== USED: %d points (saves within %.0f in averaged) ==", curve.size(),
                    RobotConstants.Launcher.SHOT_TABLE_MERGE));
            for (double[] p : curve) {
                panels.addLine(String.format("%.1f in   %.0f ticks/s   %s   (%d saves)", p[0], p[1], hoodText(p[3]),
                        (int) p[2]));
            }
        }
        panels.addLine("Robot file: /sdcard/FIRST/data/shot_table.csv (also http://192.168.43.1:8080/shottable.csv)."
                + " Hold G2 R-stick: back to the repo's table");
        panels.update(telemetry);
        panelsDisplay.drawField(robot);
    }

    /** A hood servo position as an angle, or "no hood". */
    private static String hoodText(double position) {
        return Double.isNaN(position) ? "no hood"
                : String.format("hood %.1f° (%.3f)", Math.toDegrees(Launcher.hoodAngleAt(position)), position);
    }
}
