package org.firstinspires.ftc.teamcode.routines;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.gamepad.Gamepad;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Robot;

/**
 * 1 Cycle + Garden + Park (doc/auto-pathing.md, doc/autoPP/red_1cycle_park.pp): shoot the preloads, collect the
 * garden pollen, then park on the bottom side of the loading zone with it still on board.
 */
public class OneCycleGardenParkWithM extends AutoRoutine {
    public OneCycleGardenParkWithM(Robot robot, Alliance alliance) {
        super(robot, alliance);
    }

    @Override
    public Pose startPose() {
        return poses.farStart;
    }
    // Path methods
    private Path toLeftFlower() {
        return lineBetween(poses.farStart, poses.redLeftFlowerApproach);
    }

    private Path adjustBeforeShoot() {
        return lineBetween(poses.redLeftFlowerApproach, poses.adjustToPark);
    }
    private Path outToShoot() {
        return line(poses.adjustToPark, poses.startLaunch).linear(poses.adjustToPark, poses.startLaunch);
    }

    private Path adjustBeforePark() {
        return line(poses.startLaunch, poses.adjustToPark).linear(poses.startLaunch, poses.adjustToPark);
    }

    private Path park() {
        return line(poses.adjustToPark, poses.bottomPark).linear(poses.adjustToPark, poses.bottomPark);
    }

    @Override
    public Command autoRoutine() {
        Command flowers = sequential(
                // Preloads
                robot.launcher.idle(),
                waitMs(15000),
                robot.intake.intake(),
                // Left flower: through its approach, push in, hold with the intake on, back out
                follow(follower, toLeftFlower()),
                intakeAtFlower(poses.redLeftFlowerApproach, poses.redLeftFlowerOut, poses.redLeftFlowerIn)
        );

        Command shoot = sequential(
                follow(follower, adjustBeforeShoot()),
                follow(follower, outToShoot()),
                waitMs(1000),
                robot.shoot(),
                follow(follower, adjustBeforePark())
        );

        return sequential(
                robot.launcher.idle(),
                // Keep the turret on the hive and the flywheel at the right speed while cycling
                deadline(sequential(flowers, deadline(shoot, robot.enableFlywheel())), robot.aimAtHive()),
                follow(follower, park()),
                waitMs(2000),
                robot.intake.off(),
                robot.launcher.idle()
        );
    }
}
