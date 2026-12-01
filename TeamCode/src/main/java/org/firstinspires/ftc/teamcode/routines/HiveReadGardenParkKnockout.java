package org.firstinspires.ftc.teamcode.routines;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Hive;
import org.firstinspires.ftc.teamcode.core.MatchState;
import org.firstinspires.ftc.teamcode.core.Robot;
import org.firstinspires.ftc.teamcode.util.MatchLog;
import org.psilynx.psikit.core.Logger;

/**
 * TwoCycleGardenParkKnockout, but the hive's tags pick where the garden pollen is shot from. It doesn't assume the
 * preloads tipped the hive.
 *
 * Shoot the preloads, collect the garden pollen, then stop at the center line (audience side) and look at the hive.
 * The tags only face the side of the field where the up cell is:
 * - Our tags in view, reading RIGHT up: the preloads didn't tip it (or it tipped back). Back to the start launch spot,
 *   shoot into the RIGHT cell, then up the middle to the far flower.
 * - No tags in view (they face the rear wall): LEFT is up. Up the middle and shoot from the flower-side launch spot,
 *   as TwoCycleGardenParkKnockout does.
 * - Tags reading LEFT up from here (unlikely: they'd face away): LEFT, the same.
 * If the Limelight never saw our tags at all this match (missing, or off its pipeline), it can't tell, so it goes by
 * MatchState.hive, which assumes the preloads tipped it, as the original routine does.
 *
 * Either way it ends with the far-flower knockout and parks on the top side of the loading zone. Hive vision stays on
 * the whole time, so MatchState.hive (and the turret's aim) also follows the tags whenever it reads them.
 */
public class HiveReadGardenParkKnockout extends AutoRoutine {
    // At the center line: how long to look for our tags at most, and how old a reading still counts as seen there
    private static final long LOOK_MS = 500;
    private static final double FRESH_S = 0.3;

    private String stage = "start";

    public HiveReadGardenParkKnockout(Robot robot, Alliance alliance) {
        super(robot, alliance);
    }

    @Override
    public Pose startPose() {
        return poses.start;
    }

    @Override
    public void setUp() {
        robot.hiveVision.setEnabled(true);
    }

    // Path methods (as TwoCycleGardenParkKnockout)
    private Path startToLaunch() {
        return line(poses.start, poses.startLaunch).linear(poses.start, poses.startLaunch);
    }

    private Path prepareGardenIntake() {
        return line(poses.startLaunch, poses.gardenBorder).linear(poses.startLaunch, poses.gardenBorder);
    }

    private Path gardenIntake1() {
        return line(poses.gardenBorder, poses.gardenIntake).linear(poses.gardenBorder, poses.gardenIntake);
    }

    private Path gardenIntakeBack() {
        return line(poses.gardenIntake, poses.gardenIntakeBack).linear(poses.gardenIntake, poses.gardenIntakeBack);
    }

    private Path gardenIntake2() {
        return line(poses.gardenIntakeBack, poses.gardenIntake).linear(poses.gardenIntakeBack, poses.gardenIntake);
    }

    private Path gardenToCenterLine() {
        return line(poses.gardenIntake, poses.gardenCenterLine).linear(poses.gardenIntake, poses.gardenCenterLine);
    }

    // RIGHT up: back to the start launch spot, and from there to the center line again
    private Path centerLineToStartLaunch() {
        return line(poses.gardenCenterLine, poses.startLaunch).linear(poses.gardenCenterLine, poses.startLaunch);
    }

    private Path startLaunchToCenterLine() {
        return line(poses.startLaunch, poses.gardenCenterLine).linear(poses.startLaunch, poses.gardenCenterLine);
    }

    private Path centerLineToFlowerLaunch() {
        return line(poses.gardenCenterLine, poses.flowerLaunch).linear(poses.gardenCenterLine, poses.flowerLaunch);
    }

    private Path adjustFarLaunch() {
        return line(poses.flowerLaunch, poses.flowerLaunchHeading).linear(poses.flowerLaunch, poses.flowerLaunchHeading);
    }

    private Path toFarFlower() {
        return line(poses.flowerLaunchHeading, poses.redFarFlowerOut).linear(poses.flowerLaunchHeading, poses.redFarFlowerOut);
    }

    private Path farFlowerIn() {
        return line(poses.redFarFlowerOut, poses.redFarFlowerIn).linear(poses.redFarFlowerOut, poses.redFarFlowerIn);
    }

    private Path farFlowerOut() {
        return line(poses.redFarFlowerIn, poses.redFarFlowerOut).linear(poses.redFarFlowerIn, poses.redFarFlowerOut);
    }

    private Path farFlowerBackout() {
        return line(poses.redFarFlowerIn, poses.redFarFlowerBackout).linear(poses.redFarFlowerIn, poses.redFarFlowerBackout);
    }

    private Path park() {
        return line(poses.redFarFlowerBackout, poses.topPark).linear(poses.redFarFlowerBackout, poses.topPark);
    }

    @Override
    public Command autoRoutine() {
        Command cycles = sequential(
                // Preloads into the RIGHT cell (up at the start); they should tip it. If they don't, hive vision sees
                // the RIGHT cell's tags still facing us and switches MatchState.hive back
                instant(() -> stage("preloads")),
                follow(follower, startToLaunch()),
                robot.shoot(),
                robot.flipHive(),

                // Garden: intake on the way in, stop once out at the center line
                instant(() -> stage("garden")),
                robot.intake.intake(),
                follow(follower, prepareGardenIntake()),
                follow(follower, gardenIntake1()).raceWith(waitMs(1500)),
                waitMs(1000),
                follow(follower, gardenIntakeBack()),
                follow(follower, gardenIntake2()).raceWith(waitMs(1500)),
                waitMs(1000),
                follow(follower, gardenToCenterLine()),

                // Look at the hive, then shoot from the side whose cell is up
                instant(() -> stage("reading the hive")),
                waitUntil(this::tagsFresh).raceWith(waitMs(LOOK_MS)),
                lazy(() -> {
                    Hive up = readHive();
                    return sequential(robot.setHive(up), up == Hive.RIGHT ? shootRight() : shootLeft());
                }),

                // Far flower knockout (both branches end at flowerLaunchHeading)
                instant(() -> stage("far flower")),
                follow(follower, toFarFlower()),
                follow(follower, farFlowerIn()).raceWith(waitMs(1000)),
                waitMs(500),
                follow(follower, farFlowerOut()),
                follow(follower, farFlowerIn()).raceWith(waitMs(1000)),
                waitMs(500),
                follow(follower, farFlowerBackout())
        );

        return sequential(
                // Keep the turret on the hive and the flywheel at the right speed while cycling
                deadline(cycles, robot.aimAtHive(), robot.enableFlywheel()),
                instant(() -> stage("parking")),
                follow(follower, park()),
                waitMs(2000),
                robot.intake.off(),
                robot.launcher.idle(),
                instant(() -> stage("parked"))
        );
    }

    /** RIGHT cell up: shoot from the start launch spot (in front of it), then up the middle to the flower side. */
    private Command shootRight() {
        return sequential(
                follow(follower, centerLineToStartLaunch()),
                robot.shoot(),
                robot.flipHive(),
                follow(follower, startLaunchToCenterLine()),
                follow(follower, centerLineToFlowerLaunch()),
                follow(follower, adjustFarLaunch()));
    }

    /** LEFT cell up: up the middle and shoot from the flower-side launch spot, as TwoCycleGardenParkKnockout. */
    private Command shootLeft() {
        return sequential(
                follow(follower, centerLineToFlowerLaunch()),
                follow(follower, adjustFarLaunch()),
                robot.shoot(),
                robot.flipHive());
    }

    /** Our tags have been read just now (we're on the audience side, so the RIGHT cell is up). */
    private boolean tagsFresh() {
        return robot.hiveVision.secondsSinceRead() < FRESH_S;
    }

    /**
     * Which cell is up, from the center line on the audience side: what our tags say if they're in view; LEFT if
     * they're not but the Limelight has seen them this match (they face the rear wall); MatchState.hive if it never
     * has.
     */
    private Hive readHive() {
        Hive up;
        String why;
        if (tagsFresh()) {
            up = robot.hiveVision.lastReadUp();
            why = "tags read " + up;
        } else if (robot.hiveVision.lastReadUp() != null) {
            up = Hive.LEFT;
            why = "no tags facing us";
        } else {
            up = MatchState.hive;
            why = "never saw tags, assuming " + up;
        }
        stage("shooting " + up + " (" + why + ")");
        return up;
    }

    @Override
    public String status() {
        return stage;
    }

    private void stage(String stage) {
        this.stage = stage;
        if (MatchLog.active()) Logger.recordOutput("HiveRead/stage", stage);
    }
}
