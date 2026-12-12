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
 * flower's pollen (push in and hold, AutoRoutine.intakeAtFlower), then drive to the opposite side and shoot all of it from the
 * flower-side launch spot (flowerLaunchHeading, as in {@link TwoCycleGardenParkKnockout}). Then intake the far
 * (rear-wall) flower's pollen the same way and park on the top side of the loading zone with it on board and the
 * intake still running.
 */
public class OneCycleGardenParkWithFlowers extends AutoRoutine {
    // On the way from the left flower to the far one: a straight line between them clips the end of the hive's foot
    // (x 46.27..48.27, y up to 92.5), so go up at x = 31 first (Four Cycle's corridor)
    private final Pose farSide;

    public OneCycleGardenParkWithFlowers(Robot robot, Alliance alliance) {
        super(robot, alliance);
        farSide = poseFactory.of(31, 118, 90);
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

    // Flowers: each is intakeAtFlower(Approach, Out, In), from and back to its Approach spot (FieldPoses)
    private Path toLeftFlower() {
        return lineBetween(poses.adjustToPark, poses.redLeftFlowerApproach);
    }

    // Left flower to the far side, up the alliance-wall side to stay clear of the hive's foot
    private Path leftFlowerToFarSide() {
        return lineBetween(poses.redLeftFlowerApproach, farSide);
    }

    private Path farSideToFarFlower() {
        return lineBetween(farSide, poses.redFarFlowerApproach);
    }

    // Opposite-side shot: from the far flower's approach spot to the flower-side launch spot, and back
    private Path farFlowerToLaunch() {
        return lineBetween(poses.redFarFlowerApproach, poses.flowerLaunchHeading);
    }

    private Path launchToFarFlower() {
        return lineBetween(poses.flowerLaunchHeading, poses.redFarFlowerApproach);
    }

    private Path park() {
        return lineBetween(poses.redFarFlowerApproach, poses.topPark);
    }

    @Override
    public Command autoRoutine() {
        Command cycle = sequential(
                // Preloads
                robot.intake.intake(),
                follow(follower, startToLaunch()),
                waitMs(2000),
                robot.shootPreloads(),
                // Tip
                robot.flipHive(),

                // Garden: drive in twice, backing up between, so the corner ball can roll out for the second try
                follow(follower, prepareGardenIntake()),
                follow(follower, gardenIntake1()).raceWith(waitMs(1500)),
                waitMs(1000),
                // Back up and push in again, so a ball left in the corner gets a second try
                follow(follower, gardenIntakeBack()),
                follow(follower, gardenIntake2()).raceWith(waitMs(1500)),
                waitMs(1000),
                follow(follower, adjustBeforePark()),

                // Left flower: through its approach, push in, hold with the intake on, back out
                follow(follower, toLeftFlower()),
                intakeAtFlower(poses.redLeftFlowerApproach, poses.redLeftFlowerOut, poses.redLeftFlowerIn),

                // Opposite side: up the alliance-wall side, past the far flower's approach spot, to the flower-side launch
                // spot, and shoot the garden + left flower pollen
                follow(follower, leftFlowerToFarSide()),
                follow(follower, farSideToFarFlower()),
                follow(follower, farFlowerToLaunch()),
                // Into LEFT if the preloads tipped the hive, else across to RIGHT and back
                shootUpCellFromFlowerSide(),
                // Second tip (as in Two Cycle Garden Park Knockout)
                robot.flipHive(),

                // Far flower: through its approach to its Out spot, push in, hold with the intake on, back out. Its pollen is carried into
                // the park
                follow(follower, launchToFarFlower()),
                intakeAtFlower(poses.redFarFlowerApproach, poses.redFarFlowerOut, poses.redFarFlowerIn)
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
