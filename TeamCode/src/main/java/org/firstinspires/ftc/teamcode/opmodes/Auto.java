package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.ivy.Scheduler.schedule;
import static org.firstinspires.ftc.teamcode.util.Html.bold;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.core.Hive;
import org.firstinspires.ftc.teamcode.core.MatchState;
import org.firstinspires.ftc.teamcode.core.Robot;
import org.firstinspires.ftc.teamcode.core.RobotConstants;
import org.firstinspires.ftc.teamcode.routines.AutoRoutine;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.routines.Routines;
import org.firstinspires.ftc.teamcode.util.Html;
import org.firstinspires.ftc.teamcode.util.MatchLog;
import org.firstinspires.ftc.teamcode.util.PanelsDisplay;
import org.firstinspires.ftc.teamcode.util.PathLog;

import java.util.List;

/** The only competition auto. Pick the alliance and routine during init; the routines live in {@link Routines}. */
@Autonomous(name = "Auto", group = "Competition")
public class Auto extends OpMode {
    // Static so the last pick is remembered between runs
    private static Routines selected = null;

    private Robot robot;
    private Follower follower;
    private List<Routines> routines;
    private PathLog pathLog;
    private AutoRoutine running; // the one start() scheduled
    private PanelsDisplay panelsDisplay;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        Scheduler.reset();
        MatchLog.start("Auto");

        robot = new Robot(hardwareMap);
        robot.velocityCompensation = false; // aim as if standing still (see Robot.velocityCompensation)
        follower = robot.drivebase.getFollower();
        panelsDisplay = new PanelsDisplay();

        // New match: both alliances start with the RIGHT cell up
        MatchState.hive = Hive.RIGHT;

        routines = Routines.enabled();
        if (routines.isEmpty()) throw new IllegalStateException("Every routine is @Disabled");
        if (!routines.contains(selected)) selected = routines.get(0);
    }

    @Override
    public void init_loop() {
        MatchState.selectAlliance(gamepad1, 1, telemetry);
        int index = routines.indexOf(selected);
        if (gamepad1.dpadDownWasPressed()) index = (index + 1) % routines.size();
        if (gamepad1.dpadUpWasPressed()) index = (index + routines.size() - 1) % routines.size();
        selected = routines.get(index);
        AutoRoutine routine = selected.create(robot, MatchState.alliance);
        // ARDUCAM DISABLED: no ball camera to open for the routine
//         if (routine.usesBallVision()) {
//             robot.ballVision.enable(false); // the camera takes a moment to open
//             robot.ballVision.prepare();
//         } else robot.ballVision.stop(); // opened scrolling past one that does: its pipeline would eat loop time

        telemetry.addData("Routine", "%s   (%d/%d, dpad ↑↓)", bold(selected.toString()), index + 1, routines.size());
        Pose start = routine.startPose();
        telemetry.addData("Place robot at", "x %.1f  y %.1f  h %.0f°", start.x(), start.y(), Math.toDegrees(start.heading()));
        // The turret's encoder is absolute within ±60° of forward: past that it would read the wrong wrap
        double turret = Math.toDegrees(robot.readTurretAngle());
        if (Math.abs(turret) > 45) {
            telemetry.addLine(Html.color(bold(String.format("Turret reads %.0f°: face it forward and INIT again", turret)), Html.RED));
        } else telemetry.addData("Turret", "%.0f° (check it points there)", turret);
        // The pose leans on the hive's tags (and Solo Carry on them for which cell is up): check the Limelight sees them
        int tags = robot.hiveVision.tagsInView();
        if (tags > 0) telemetry.addData("Limelight", "%d hive tags in view", tags);
        else if (tags < 0) telemetry.addLine(Html.color(bold("No Limelight in the configuration"), Html.YELLOW));
        else if (robot.hiveVision.tagsWithout3d() > 0) {
            telemetry.addLine(Html.color(bold("Limelight sees hive tags but no 3D pose: turn on Full 3D in its pipeline"), Html.RED));
        } else telemetry.addLine(Html.color(bold("Limelight sees no hive tags (fine if the hive is out of its view;"
                + " don't turn the turret to check)"), Html.YELLOW));
        telemetry.update();
    }

    @Override
    public void start() {
        // Alliance and routine are picked in init_loop, so the routine is built here instead of init()
        AutoRoutine routine = selected.create(robot, MatchState.alliance);
        follower.setPose(routine.startPose());
        // Read the hive from its tags in every auto (must be set before robot.start(), which starts the camera)
        robot.hiveVision.setEnabled(RobotConstants.Vision.AUTO_HIVE_DETECTION);
        routine.setUp();

        robot.start();
        if (RobotConstants.Launcher.AUTO_MANUAL_SHOT) {
            // Preset flywheel speed and hood per launch zone (AUTO_CLOSE_* in the audience half, AUTO_FAR_* in the
            // rear half); no table, no offsets on top. The turret still aims
            robot.launcher.setManualShot(true);
            robot.launcher.setManualShotByZone(true);
        } else if (RobotConstants.Launcher.AUTO_FIXED_HOOD) {
            // One hood angle for every Auto shot (the offset doesn't apply to a held hood)
            // The setting is the hood from vertical (the team's 15°..35°); the code works in launch angle, 90° minus it
            robot.launcher.setHoodOverride(Math.toRadians(90 - RobotConstants.Launcher.AUTO_HOOD_FROM_VERTICAL_DEG));
        } else {
            robot.launcher.setHoodNudge(Math.toRadians(RobotConstants.Launcher.AUTO_HOOD_OFFSET_DEG));
        }
        robot.fixedFlywheelSpeed = RobotConstants.Launcher.AUTO_MANUAL_SHOT ? 0 : RobotConstants.Launcher.AUTO_FLYWHEEL_SPEED;
        robot.launcher.setTurretNudge(Math.toRadians(RobotConstants.Launcher.AUTO_TURRET_OFFSET_DEG));
        // Every run is logged for the path planner (tools/path-planner, Logs tab)
        pathLog = PathLog.start(hardwareMap, follower, selected.toString(), MatchState.alliance);
        schedule(routine.autoRoutine());
        running = routine;
        loopTimer.reset();
    }

    @Override
    public void loop() {
        MatchLog.beginLoop();
        robot.update(); // updates the follower
        Scheduler.execute();

        // Saved every loop so TeleOp gets the latest pose however Auto ends
        MatchState.pose = follower.pose();
        MatchState.turretAngle = robot.launcher.getTurretAngle();

        Pose pose = follower.pose();
        telemetry.addLine(bold(selected.toString()) + Html.GAP + Html.alliance(MatchState.alliance)
                + Html.GAP + bold("Hive: " + MatchState.hive));
        telemetry.addLine(String.format("Pose  x %.1f  y %.1f  h %.0f°", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addLine("Follower " + follower.mode());
        // Which hood code is running (Dec 12: fixed Auto hood): "FIXED 18.0° from vertical (72.0° launch) servo 0.644"
        double hood = robot.launcher.getHoodTarget();
        if (robot.launcher.isManualShot()) telemetry.addLine(robot.launcher.shotModeSummary());
        telemetry.addLine(String.format("Hood  %s %.1f° from vertical (%.1f° launch)  servo %.3f",
                robot.launcher.isManualShot() ? "MANUAL"
                        : RobotConstants.Launcher.AUTO_FIXED_HOOD ? "FIXED" : "auto", 90 - Math.toDegrees(hood),
                Math.toDegrees(hood), Launcher.hoodPosition(hood)));
        if (running.status() != null) telemetry.addLine("Doing  " + running.status());
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        telemetry.addLine(String.format("Loop  %.1f ms  (%.0f Hz)", loopMs, 1000 / loopMs));

        telemetry.addLine(Html.color("──── details ────", Html.GRAY));
        robot.telemetry(telemetry);
        telemetry.update();

        panelsDisplay.update(robot, loopMs);
        robot.log(loopMs);
        MatchLog.endLoop();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (pathLog != null) pathLog.close();
        robot.stop();
        MatchLog.stop();
    }
}
