package org.firstinspires.ftc.teamcode.routines;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Hive;
import org.firstinspires.ftc.teamcode.core.MatchState;
import org.firstinspires.ftc.teamcode.core.Robot;

/**
 * 2 Cycles (Garden) + Far Flower + Park (doc/auto-pathing.md, doc/autoPP/red_2cycle_park.pp): shoot the preloads,
 * collect the garden pollen, drive up the middle and shoot it from the flower-side launch spot, intake the far
 * (rear-wall) flower's pollen by sliding in and out against it, then shoot that into whichever cell is up and park:
 * <ul>
 *   <li>LEFT (rear) cell up: from the flower-side launch spot, then park on the top side of the loading zone.</li>
 *   <li>RIGHT (audience) cell up: its opening faces the audience wall, so it can't be shot from the flower side (the
 *       shot model finds no shot; FlowerLaunchShotTest). Back down the middle to rightLaunch, shoot, then park on the
 *       bottom side. Only if there's time (AUDIENCE_SHOT_LATEST_S); otherwise keep the balls and park on the top
 *       side.</li>
 * </ul>
 * The up cell is MatchState.hive: this auto doesn't read the hive, it assumes each volley tipped it (flipHive), so
 * after the two volleys it's normally RIGHT.
 */
public class TwoCycleGardenParkKnockout extends AutoRoutine {
    /**
     * Latest time into Auto (seconds) to start the audience-side trip for the RIGHT cell: about 150 in of driving
     * (~5 s), robot.shoot() (up to 2 s waiting to be ready + AUTO_SHOOT_MS), about 90 in to park (~3 s), and a margin.
     * TODO: time a run on the field and adjust.
     */
    static final double AUDIENCE_SHOT_LATEST_S = 17;

    private final ElapsedTime clock = new ElapsedTime();

    public TwoCycleGardenParkKnockout(Robot robot, Alliance alliance) {
        super(robot, alliance);
    }

    @Override
    public void setUp() {
        clock.reset();
    }

    @Override
    public Pose startPose() {
        return poses.start;
    }

    // Path methods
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

    private Path centerLineToFlowerLaunch() {
        return line(poses.gardenCenterLine, poses.flowerLaunch).linear(poses.gardenCenterLine, poses.flowerLaunch);
    }

    private Path adjustFarLaunch() {
        return line(poses.flowerLaunch, poses.flowerLaunchHeading).linear(poses.flowerLaunch, poses.flowerLaunchHeading);
    }

    // Far flower: to the approach spot, Out, In, Out, In, then back to the approach spot
    private Path farFlowerApproach() {
        return line(poses.flowerLaunchHeading, poses.redFarFlowerApproach).linear(poses.flowerLaunchHeading, poses.redFarFlowerApproach);
    }

    private Path toFarFlower() {
        return line(poses.redFarFlowerApproach, poses.redFarFlowerOut).linear(poses.redFarFlowerApproach, poses.redFarFlowerOut);
    }

    private Path farFlowerIn() {
        return line(poses.redFarFlowerOut, poses.redFarFlowerIn).linear(poses.redFarFlowerOut, poses.redFarFlowerIn);
    }

    private Path farFlowerOut() {
        return line(poses.redFarFlowerIn, poses.redFarFlowerOut).linear(poses.redFarFlowerIn, poses.redFarFlowerOut);
    }

    private Path farFlowerReturn() {
        return line(poses.redFarFlowerIn, poses.redFarFlowerApproach).linear(poses.redFarFlowerIn, poses.redFarFlowerApproach);
    }

    // Flower pollen into the LEFT cell: from the flower-side launch spot, park top
    private Path approachToLaunch() {
        return line(poses.redFarFlowerApproach, poses.flowerLaunchHeading).linear(poses.redFarFlowerApproach, poses.flowerLaunchHeading);
    }

    private Path launchToTopPark() {
        return line(poses.flowerLaunchHeading, poses.topPark).linear(poses.flowerLaunchHeading, poses.topPark);
    }

    // Flower pollen into the RIGHT cell: back down the middle (the way the garden pollen came up) to rightLaunch,
    // park bottom
    private Path approachToFlowerLaunch() {
        return line(poses.redFarFlowerApproach, poses.flowerLaunch).linear(poses.redFarFlowerApproach, poses.flowerLaunch);
    }

    private Path flowerLaunchToCenterLine() {
        return line(poses.flowerLaunch, poses.gardenCenterLine).linear(poses.flowerLaunch, poses.gardenCenterLine);
    }

    private Path centerLineToRightLaunch() {
        return line(poses.gardenCenterLine, poses.rightLaunch).linear(poses.gardenCenterLine, poses.rightLaunch);
    }

    private Path rightLaunchToBottomPark() {
        return line(poses.rightLaunch, poses.bottomPark).linear(poses.rightLaunch, poses.bottomPark);
    }

    // Out of time for the RIGHT trip: keep the balls and park top from the approach spot
    private Path approachToTopPark() {
        return line(poses.redFarFlowerApproach, poses.topPark).linear(poses.redFarFlowerApproach, poses.topPark);
    }

    @Override
    public Command autoRoutine() {
        Command cycles = sequential(
                // Preloads
                follow(follower, startToLaunch()),
                robot.shoot(),
                // Tip
                robot.flipHive(),

                // Garden: intake on the way in (it stays on from here; shooting puts it back on after)
                robot.intake.intake(),
                follow(follower, prepareGardenIntake()),
                follow(follower, gardenIntake1()).raceWith(waitMs(1500)),
                waitMs(1000),
                follow(follower, gardenIntakeBack()),
                follow(follower, gardenIntake2()).raceWith(waitMs(1500)),
                waitMs(1000),
                follow(follower, gardenToCenterLine()),

                // Up the middle to the other side and shoot the garden pollen
                follow(follower, centerLineToFlowerLaunch()),
                follow(follower, adjustFarLaunch()),
                robot.shoot(),
                // Second tip
                robot.flipHive(),

                // Far flower: approach, Out, slide In / Out / In (intaking), then back to the approach spot
                robot.intake.intake(),
                follow(follower, farFlowerApproach()),
                follow(follower, toFarFlower()),
                follow(follower, farFlowerIn()).raceWith(waitMs(1000)),
                waitMs(500),
                follow(follower, farFlowerOut()),
                follow(follower, farFlowerIn()).raceWith(waitMs(1000)),
                waitMs(500),
                follow(follower, farFlowerReturn())
        );

        return sequential(
                // Keep the turret on the hive and the flywheel at the right speed while cycling and shooting
                deadline(cycles, robot.aimAtHive(), robot.enableFlywheel()),
                // The far flower's pollen into whichever cell is up now, then park
                lazy(this::shootFlowerPollenAndPark),
                waitMs(2000),
                robot.intake.off(),
                robot.launcher.idle()
        );
    }

    /** Decided when the far flower is done: which cell is up, and whether there's time to reach the RIGHT cell. */
    private Command shootFlowerPollenAndPark() {
        if (MatchState.hive == Hive.LEFT) {
            return sequential(
                    deadline(sequential(follow(follower, approachToLaunch()), robot.shoot()),
                            robot.aimAtHive(), robot.enableFlywheel()),
                    follow(follower, launchToTopPark()));
        }
        if (clock.seconds() <= AUDIENCE_SHOT_LATEST_S) {
            return sequential(
                    deadline(sequential(
                                    follow(follower, approachToFlowerLaunch()),
                                    follow(follower, flowerLaunchToCenterLine()),
                                    follow(follower, centerLineToRightLaunch()),
                                    robot.shoot()),
                            robot.aimAtHive(), robot.enableFlywheel()),
                    follow(follower, rightLaunchToBottomPark()));
        }
        return follow(follower, approachToTopPark());
    }
}
