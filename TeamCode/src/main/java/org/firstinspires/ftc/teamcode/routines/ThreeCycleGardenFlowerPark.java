package org.firstinspires.ftc.teamcode.routines;

import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Hive;
import org.firstinspires.ftc.teamcode.core.Robot;

/**
 * 3-cycle solo routine: {@link FourCycleGardenFlowersPark}'s first three volleys, then park, skipping the left-flower
 * trip. It reuses that routine's paths (built on the shared {@link FieldPoses}), timings, park routing and 26.5 s park
 * clock guard, so tuning a pose in FieldPoses tunes it here too.
 * <ol>
 *   <li>From {@code start}, drive to {@code startLaunch} and shoot the preloads into the RIGHT cell (Tip #1, LEFT cell
 *       now up).</li>
 *   <li>{@code gardenBorder} → {@code gardenIntake} to intake the garden pollen, back up and push in again, then
 *       back out.</li>
 *   <li>Drive up the alliance-wall corridor, past {@code redFarFlowerApproach} to {@code flowerLaunchHeading}, and
 *       shoot the garden pollen into LEFT.</li>
 *   <li>To {@code redFarFlowerOut}, lower the matchloader, push in toward {@code redFarFlowerIn} and hold, back out,
 *       raise it, and shoot from {@code flowerLaunchHeading} into LEFT.</li>
 *   <li>Park on {@code topPark} (the rear end of the loading zone), which is right there.</li>
 * </ol>
 * No tip check after the last volley: it only matters for where a fourth volley would go.
 */
public class ThreeCycleGardenFlowerPark extends FourCycleGardenFlowersPark {
    public ThreeCycleGardenFlowerPark(Robot robot, Alliance alliance) {
        super(robot, alliance);
    }

    @Override
    public Command autoRoutine() {
        Command cycles = sequential(
                // 1. Preloads from startLaunch (Tip #1)
                setStage("preloads"),
                follow(follower, startToLaunch()),
                robot.shootPreloads(),
                // setHive (not flipHive) so HiveVision holds off while the hive finishes tipping
                robot.setHive(Hive.LEFT),

                // 2. Garden pickup (nose-in, then back up and a second push for the corner pollen)
                setStage("garden"),
                robot.intake.intake(),
                follow(follower, launchToGarden()),
                follow(follower, gardenPushIn()).raceWith(waitMs(GARDEN_PUSH_TIMEOUT_MS)),
                waitMs(GARDEN_DWELL_MS),
                follow(follower, gardenBackUp()),
                follow(follower, gardenPushIn2()).raceWith(waitMs(GARDEN_PUSH2_TIMEOUT_MS)),
                waitMs(GARDEN_DWELL2_MS),
                follow(follower, gardenBackOut()),

                // 3. Up the alliance-wall corridor, past the far flower's approach spot, to the flower-side launch spot
                setStage("to rear flower"),
                follow(follower, gardenToCorridorLow()),
                follow(follower, corridorUp()),
                follow(follower, corridorToFarFlower()),
                follow(follower, farFlowerToLaunch()),

                // 4. Cycle 2: garden pollen into LEFT
                setStage("shoot garden -> LEFT"),
                // Into LEFT if the preloads tipped the hive, else across to RIGHT (which then tips it: LEFT up) and back
                shootUpCellFromFlowerSide(robot.setHive(Hive.LEFT)),

                // 5. Rear flower: through its approach to its Out spot, matchloader down, push in and hold, back out, matchloader up
                setStage("rear flower intake"),
                robot.intake.intake(),
                follow(follower, launchToFarFlower()),
                // Wedge down at Out, up once backed out to Out
                intakeAtFlower(poses.redFarFlowerApproach, poses.redFarFlowerOut, poses.redFarFlowerIn,
                        sequential(robot.matchloader.down(), waitMs(MATCHLOADER_DROP_MS)), robot.matchloader.up()),
                follow(follower, farFlowerToLaunch()),

                // 6. Cycle 3: rear-flower pollen into LEFT
                setStage("shoot rear flower -> LEFT"),
                robot.shoot()
        );

        return sequential(
                deadline(
                        cycles.raceWith(waitUntil(this::timeToPark)),
                        robot.aimAtHive(),
                        robot.enableFlywheel()
                ),
                // Same cleanup as Four Cycle, whether the cycles finished or the park clock cut them short
                robot.matchloader.up(),
                robot.stopShooting(),
                robot.intake.off(),
                robot.launcher.idle(),
                setStage("parking"),
                // From the flower-side launch spot this goes to topPark (the rear end of the loading zone)
                lazy(this::parkFromCurrentPose),
                setStage("parked")
        );
    }
}
