package org.firstinspires.ftc.teamcode.routines;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Robot;

/**
 * 1 Cycle + Garden + Flowers + Park: shoot the preloads, collect the garden pollen, intake the left (alliance-wall)
 * flower's pollen by sliding in and out against it, then drive to the opposite side and shoot all of it from the
 * flower-side launch spot (flowerLaunchHeading, as in {@link TwoCycleGardenParkKnockout}). Then intake the far
 * (rear-wall) flower's pollen the same way and park on the top side of the loading zone with it on board and the
 * intake still running.
 */
public class OneCycleGardenParkWithFlowers extends AutoRoutine {
    public OneCycleGardenParkWithFlowers(Robot robot, Alliance alliance) {
        super(robot, alliance);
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

    private Path adjustBeforePark() {
        return line(poses.gardenIntake, poses.adjustToPark).linear(poses.gardenIntake, poses.adjustToPark);
    }

    // Left flower: arrive at the Out spot facing the wall, slide In / Out / In, then back off the wall
    private Path approachLeftFlower() {
        return line(poses.adjustToPark, poses.redLeftFlowerApproach).linear(poses.adjustToPark, poses.redLeftFlowerApproach);
    }

    private Path toLeftFlower() {
        return line(poses.redLeftFlowerApproach, poses.redLeftFlowerOut).linear(poses.redLeftFlowerApproach, poses.redLeftFlowerOut);
    }

    private Path leftFlowerIn() {
        return line(poses.redLeftFlowerOut, poses.redLeftFlowerIn).linear(poses.redLeftFlowerOut, poses.redLeftFlowerIn);
    }

    private Path leftFlowerOut() {
        return line(poses.redLeftFlowerIn, poses.redLeftFlowerOut).linear(poses.redLeftFlowerIn, poses.redLeftFlowerOut);
    }

    private Path leftFlowerBackout() {
        return line(poses.redLeftFlowerIn, poses.redLeftFlowerBackout).linear(poses.redLeftFlowerIn, poses.redLeftFlowerBackout);
    }

    // Far flower: to the approach spot, Out, In, Out, In, then back to the approach spot
    private Path farFlowerApproach() {
        return line(poses.redLeftFlowerBackout, poses.redFarFlowerApproach).linear(poses.redLeftFlowerBackout, poses.redFarFlowerApproach);
    }

    // Opposite-side shot: from the approach spot to the flower-side launch spot, and back
    private Path approachToLaunch() {
        return line(poses.redFarFlowerApproach, poses.flowerLaunchHeading).linear(poses.redFarFlowerApproach, poses.flowerLaunchHeading);
    }

    private Path launchToApproach() {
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

    private Path park() {
        return line(poses.redFarFlowerApproach, poses.topPark).linear(poses.redFarFlowerApproach, poses.topPark);
    }

    @Override
    public Command autoRoutine() {
        Command cycle = sequential(
                // Preloads
                robot.intake.intake(),
                follow(follower, startToLaunch()),
                waitMs(2000),
                robot.shoot(),
                // Tip
                robot.flipHive(),

                // Garden: drive in twice, backing up between, so the corner ball can roll out for the second try
                follow(follower, prepareGardenIntake()),
                follow(follower, gardenIntake1()).raceWith(waitMs(1500)),
                waitMs(1000),
                follow(follower, gardenIntakeBack()),
                follow(follower, gardenIntake2()).raceWith(waitMs(1500)),
                waitMs(1000),
                follow(follower, adjustBeforePark()),

                // Left flower: slide in and out against it, intaking its pollen
                robot.intake.intake(),
                follow(follower, approachLeftFlower()),
                follow(follower, toLeftFlower()),
                follow(follower, leftFlowerIn()).raceWith(waitMs(1000)),
                waitMs(500),
                follow(follower, leftFlowerOut()),
                follow(follower, leftFlowerIn()).raceWith(waitMs(1000)),
                waitMs(500),
                follow(follower, leftFlowerBackout()),

                // Opposite side: around the hive's foot (via the far flower's approach spot) to the flower-side launch
                // spot, and shoot the garden + left flower pollen
                follow(follower, farFlowerApproach()),
                follow(follower, approachToLaunch()),
                robot.shoot(),
                // Second tip (as in Two Cycle Garden Park Knockout)
                robot.flipHive(),

                // Far flower: back to the approach spot, Out, slide In / Out / In (intaking), then back to the approach
                // spot. Its pollen is carried into the park
                robot.intake.intake(),
                follow(follower, launchToApproach()),
                follow(follower, toFarFlower()),
                follow(follower, farFlowerIn()).raceWith(waitMs(1000)),
                waitMs(500),
                follow(follower, farFlowerOut()),
                follow(follower, farFlowerIn()).raceWith(waitMs(1000)),
                waitMs(500),
                follow(follower, farFlowerReturn())
        );

        return sequential(
                // Keep the turret on the hive and the flywheel at the right speed while cycling
                deadline(cycle, robot.aimAtHive(), robot.enableFlywheel()),
                follow(follower, park()),
                waitMs(2000),
                robot.intake.off(),
                robot.launcher.idle()
        );
    }
}
