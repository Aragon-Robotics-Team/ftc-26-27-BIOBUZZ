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
 * trip. It reuses that routine's poses, paths, timings, park routing and 26.5 s park clock guard, so tuning a pose there
 * tunes it here too.
 * <ol>
 *   <li>Start sideways against the audience wall (heading 180°) and shoot the preloads into the RIGHT cell (Tip #1,
 *       LEFT cell now up).</li>
 *   <li>Pull off the wall and intake the garden pollen nose-in, with a back-out and second push for the corner ball.</li>
 *   <li>Drive up the alliance-wall corridor to the rear-flower launch spot and shoot the garden pollen into LEFT.</li>
 *   <li>Lower the matchloader, intake the rear flower's pollen, pull back, raise it, and shoot into LEFT.</li>
 *   <li>Park on the top (rear) end of the loading zone, which is right there.</li>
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
                // 1. Preloads from the sideways start (Tip #1)
                setStage("preloads"),
                robot.shoot(),
                // setHive (not flipHive) so HiveVision holds off while the hive finishes tipping
                robot.setHive(Hive.LEFT),

                // 2. Garden pickup (nose-in, second push for the corner pollen)
                setStage("garden"),
                robot.intake.intake(),
                follow(follower, startToGarden()),
                follow(follower, gardenPushIn()).raceWith(waitMs(GARDEN_PUSH1_TIMEOUT_MS)),
                waitMs(GARDEN_DWELL1_MS),
                follow(follower, gardenBackOut()),
                follow(follower, gardenPushIn2()).raceWith(waitMs(GARDEN_PUSH2_TIMEOUT_MS)),
                waitMs(GARDEN_DWELL2_MS),
                follow(follower, gardenBackOut()),

                // 3. Up the alliance-wall corridor to the rear-flower launch spot
                setStage("to rear flower"),
                follow(follower, gardenToCorridorLow()),
                follow(follower, corridorUp()),
                follow(follower, corridorToRearFlower()),

                // 4. Cycle 2: garden pollen into LEFT
                setStage("shoot garden -> LEFT"),
                robot.shoot(),

                // 5. Rear flower: matchloader down, intake, pull back, matchloader up
                setStage("rear flower intake"),
                robot.intake.intake(),
                robot.matchloader.down(),
                waitMs(MATCHLOADER_DROP_MS),
                follow(follower, intoRearFlower()).raceWith(waitMs(FLOWER_PUSH_TIMEOUT_MS)),
                waitMs(FLOWER_DWELL_MS),
                follow(follower, outOfRearFlower()),
                robot.matchloader.up(),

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
                // From the rear-flower launch spot this goes to the top (rear) end of the loading zone
                lazy(this::parkFromCurrentPose),
                setStage("parked")
        );
    }
}
