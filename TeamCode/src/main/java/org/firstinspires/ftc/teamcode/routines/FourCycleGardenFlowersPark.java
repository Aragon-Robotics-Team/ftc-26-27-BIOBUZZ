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
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Hive;
import org.firstinspires.ftc.teamcode.core.MatchState;
import org.firstinspires.ftc.teamcode.core.Robot;

import java.util.ArrayList;
import java.util.List;

/**
 * Solo routine: preloads, garden, close flower. It uses the shared {@link FieldPoses} (as {@code poses}) wherever
 * another auto has the same spot, so tuning one there tunes it here too; only the alliance-wall corridor poses are this
 * routine's own. (The name stays for the menu; Dec 12 it dropped the rear-flower trip, which Three Cycle still makes.)
 * <ol>
 *   <li>From {@code start}, drive to {@code startLaunch} and shoot the preloads into the RIGHT cell (Tip #1, LEFT cell
 *       now up).</li>
 *   <li>{@code gardenBorder} → {@code gardenIntake} to intake the garden pollen, back up to {@code gardenIntakeBack}
 *       and push in again for the corner ball, then back out to {@code gardenBorder}.</li>
 *   <li>Drive up the alliance-wall (left) corridor (x = 31, clear of the hive foot bar and loading zone), past
 *       {@code redFarFlowerApproach} to {@code flowerLaunchHeading}, and shoot the garden pollen into LEFT; or, if
 *       the camera says the preloads didn't tip it, across under the hive into RIGHT, staying on that side.</li>
 *   <li>To the close (alliance-wall) flower, matchloader wedge down, push in and hold to intake its pollen.</li>
 *   <li>Time for it ({@code RIGHT_SHOT_LATEST_S} / {@code LEFT_SHOT_LATEST_S}): shoot that pollen into the up cell,
 *       then park at the nearer end of the loading zone. Else park straight away at {@code bottomPark} (the lower
 *       end, next to the flower). A 26.5 s clock guard cuts anything short so the robot still parks before 30 s.</li>
 * </ol>
 */
public class FourCycleGardenFlowersPark extends AutoRoutine {
    // ---- Tunable geometry & timing constants ----
    /** x of the alliance-wall transit corridor (clear of the left flower, loading zone and hive foot bar). */
    static final double CORRIDOR_X = 31.0;
    /** y of corridorLow, the corridor's audience end. */
    static final double CORRIDOR_LOW_Y = 32.0;

    private static final double PARK_CUTOFF_S = 26.5;
    static final long GARDEN_PUSH_TIMEOUT_MS = 1200;
    static final long GARDEN_DWELL_MS = 350;
    // Dec 12: one push left pollen in the garden, so the back-up and second push are back
    static final long GARDEN_PUSH2_TIMEOUT_MS = 1000;
    static final long GARDEN_DWELL2_MS = 250;
    static final long MATCHLOADER_DROP_MS = 200;
    // Tip check after the garden volley into LEFT: if Limelight saw LEFT tags at the launch spot, wait up to
    // TIP_CHECK_MS for HiveVision to flip or LEFT tags to disappear for TAGS_GONE_S (tags swing away on a tip).
    private static final long TIP_CHECK_MS = 700;
    private static final double TAGS_GONE_S = 0.5;
    // Close flower done by this many seconds into Auto: still shoot its pollen, then park. Later: park straight away
    // (bottomPark). RIGHT: ~1.5 s to rightLaunch + ~2.5 s shot + ~3.5 s to bottomPark. LEFT: ~3 s up the corridor to
    // flowerLaunchHeading + ~2.5 s shot + ~1.5 s to topPark. Estimates: tune on the field
    static final double RIGHT_SHOT_LATEST_S = 22.0;
    static final double LEFT_SHOT_LATEST_S = 21.0;

    // ---- This routine's own Red-side poses (rotated 180° for Blue by poseFactory); the rest come from poses ----
    // Left (alliance-wall) transit corridor: x = 31 clears left flower, loading zone (x <= 12.9), and Red Hive foot
    // bar (x >= 47.25).
    private final Pose corridorLow;
    private final Pose corridorLowForLeft;
    private final Pose corridorHigh;
    private final Pose corridorHighForLeft;

    // Corridor spots level with the loading zone park spots, to come across to them square
    private final Pose parkBottomApproach;
    private final Pose parkTopApproach;

    private final ElapsedTime clock = new ElapsedTime();
    private String stage = "init";
    private double atFlowerSideLaunchS = 0; // clock when the garden shot's step started, for the tip check

    public FourCycleGardenFlowersPark(Robot robot, Alliance alliance) {
        super(robot, alliance);

        corridorLow = poseFactory.of(CORRIDOR_X, CORRIDOR_LOW_Y, 90);
        corridorLowForLeft = poseFactory.of(CORRIDOR_X, CORRIDOR_LOW_Y, 180);
        corridorHigh = poseFactory.of(CORRIDOR_X, 118.0, 90);
        corridorHighForLeft = poseFactory.of(CORRIDOR_X, 118.0, 180);

        // Same y as the shared park spots (alliance.apply is its own inverse: gives back the red-side coordinates)
        parkBottomApproach = poseFactory.of(CORRIDOR_X, alliance.apply(poses.bottomPark).y(), 0);
        parkTopApproach = poseFactory.of(CORRIDOR_X, alliance.apply(poses.topPark).y(), 0);
    }

    @Override
    public Pose startPose() {
        return poses.start;
    }

    @Override
    public void setUp() {
        clock.reset();
    }

    @Override
    public String status() {
        return hiveCheck() == null ? stage : stage + "  (" + hiveCheck() + ")";
    }

    // ---- Path methods ----

    Path startToLaunch() {
        return line(poses.start, poses.startLaunch).linear(poses.start, poses.startLaunch);
    }

    Path launchToGarden() {
        return line(poses.startLaunch, poses.gardenBorder).linear(poses.startLaunch, poses.gardenBorder);
    }

    Path gardenPushIn() {
        return line(poses.gardenBorder, poses.gardenIntake).linear(poses.gardenBorder, poses.gardenIntake);
    }

    Path gardenBackUp() {
        return line(poses.gardenIntake, poses.gardenIntakeBack).linear(poses.gardenIntake, poses.gardenIntakeBack);
    }

    Path gardenPushIn2() {
        return line(poses.gardenIntakeBack, poses.gardenIntake).linear(poses.gardenIntakeBack, poses.gardenIntake);
    }

    Path gardenBackOut() {
        return line(poses.gardenIntake, poses.gardenBorder).linear(poses.gardenIntake, poses.gardenBorder);
    }

    Path gardenToCorridorLow() {
        return line(poses.gardenBorder, corridorLow).linear(poses.gardenBorder, corridorLow);
    }

    Path corridorUp() {
        return line(corridorLow, corridorHigh).linear(corridorLow, corridorHigh);
    }

    // Flowers: each is intakeAtFlower(Approach, Out, In), from and back to its Approach spot (FieldPoses)
    Path corridorToFarFlower() {
        return lineBetween(corridorHigh, poses.redFarFlowerApproach);
    }

    Path farFlowerToLaunch() {
        return lineBetween(poses.redFarFlowerApproach, poses.flowerLaunchHeading);
    }

    Path launchToFarFlower() {
        return lineBetween(poses.flowerLaunchHeading, poses.redFarFlowerApproach);
    }

    private Path launchToCorridor() {
        return line(poses.flowerLaunchHeading, corridorHighForLeft).linear(poses.flowerLaunchHeading, corridorHighForLeft);
    }

    private Path corridorToLeftFlower() {
        return lineBetween(corridorHighForLeft, poses.redLeftFlowerApproach);
    }

    private Path leftFlowerToRightLaunch() {
        return line(poses.redLeftFlowerApproach, poses.rightLaunch).linear(poses.redLeftFlowerApproach, poses.rightLaunch);
    }

    // After a RIGHT shot across under the hive: the alliance-wall flower is close.
    // Turns on the way to the corridor's low end (well short of the hive foot, which starts at y 51.5), then straight up
    // at the flower's heading: a straight line from rightLaunch turned within ~6 in of the foot's end
    private Path rightLaunchToCorridorLow() {
        return lineBetween(poses.rightLaunch, corridorLowForLeft);
    }

    private Path corridorLowToLeftFlower() {
        return lineBetween(corridorLowForLeft, poses.redLeftFlowerApproach);
    }

    private Path leftFlowerToCorridorHigh() {
        return line(poses.redLeftFlowerApproach, corridorHigh).linear(poses.redLeftFlowerApproach, corridorHigh);
    }

    @Override
    public Command autoRoutine() {
        Command cycles = sequential(
                // 1. Preloads from startLaunch (Tip #1)
                setStage("preloads"),
                follow(follower, startToLaunch()),
                robot.shootPreloads(),
                // Use setHive (not flipHive) so HiveVision applies its manual holdoff while the hive finishes tipping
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
                setStage("up the corridor"),
                follow(follower, gardenToCorridorLow()),
                follow(follower, corridorUp()),
                follow(follower, corridorToFarFlower()),
                follow(follower, farFlowerToLaunch()),

                // 4. Shoot the garden pollen into LEFT (still up assuming idle partner)
                setStage("shoot garden"),
                instant(() -> atFlowerSideLaunchS = clock.seconds()),
                // Into LEFT if the preloads tipped the hive, else across under it to RIGHT (which then tips it: LEFT
                // up), staying on the audience side: the close flower is next
                shootUpCellFromFlowerSide(robot.setHive(Hive.LEFT), false),
                // After a LEFT shot: did it tip? (RIGHT up, normally)
                lazy(() -> lastFlowerSideShot() == Hive.LEFT ? resolveTipAfterLeftVolley() : instant(() -> {})),

                // 5. To the close (alliance-wall) flower and intake its pollen with the matchloader wedge
                setStage("to close flower"),
                robot.intake.intake(),
                lazy(() -> lastFlowerSideShot() == Hive.RIGHT
                        ? sequential(follow(follower, rightLaunchToCorridorLow()), follow(follower, corridorLowToLeftFlower()))
                        : sequential(follow(follower, launchToCorridor()), follow(follower, corridorToLeftFlower()))),
                setStage("close flower intake"),
                // Wedge down at Out, up once backed out to Out
                intakeAtFlower(poses.redLeftFlowerApproach, poses.redLeftFlowerOut, poses.redLeftFlowerIn,
                        sequential(robot.matchloader.down(), waitMs(MATCHLOADER_DROP_MS)), robot.matchloader.up()),

                // 6. Time left: shoot that pollen into the up cell (park after, below). Else just park (bottomPark)
                lazy(this::shootCloseFlowerIfTime)
        );

        return sequential(
                deadline(
                        cycles.raceWith(waitUntil(this::timeToPark)),
                        robot.aimAtHive(),
                        robot.enableFlywheel()
                ),
                // Safe cleanup whether cycles finished normally or were cut short by the park clock guard
                robot.matchloader.up(),
                robot.stopShooting(),
                robot.intake.off(),
                robot.launcher.idle(),
                setStage("parking"),
                lazy(this::parkFromCurrentPose),
                setStage("parked")
        );
    }

    /**
     * Checks whether the garden volley into LEFT tipped it. If the Limelight saw LEFT cell tags at the launch spot, waits
     * briefly for either HiveVision to flip MatchState.hive to RIGHT or the LEFT tags to disappear (the cell tilts away
     * on a tip). If LEFT tags stay in view, keeps LEFT; if no tags were seen, assumes it tipped (RIGHT up).
     */
    private Command resolveTipAfterLeftVolley() {
        boolean sawLeftTags = leftTagsFresh(clock.seconds() - atFlowerSideLaunchS + 0.5);
        if (!sawLeftTags) {
            return robot.setHive(Hive.RIGHT);
        }
        return sequential(
                setStage("check tip"),
                waitUntil(this::leftCellTipped).raceWith(waitMs(TIP_CHECK_MS)),
                lazy(() -> {
                    if (leftCellTipped()) {
                        return MatchState.hive == Hive.RIGHT ? instant(() -> {}) : robot.setHive(Hive.RIGHT);
                    }
                    // LEFT cell tags are still steadily in view: it didn't tip
                    return instant(() -> {});
                })
        );
    }

    private boolean leftCellTipped() {
        return MatchState.hive == Hive.RIGHT || !leftTagsFresh(TAGS_GONE_S);
    }

    // Dec 12: was the aim correction's last update, which only runs with Vision.AIM_FROM_TAGS (off), so it never saw
    // tags and the tip check always assumed Tip #2. Now HiveVision's own frames
    private boolean leftTagsFresh(double maxAgeS) {
        if (!robot.hiveVision.isAvailable()) return false;
        return robot.hiveVision.secondsSinceSeen(Hive.LEFT) < maxAgeS;
    }

    /**
     * At the close flower's approach: shoot its pollen into the up cell if there's time to and still park (then the
     * routine's park takes the nearer end), else park now at bottomPark (the lower end, next to the flower).
     */
    private Command shootCloseFlowerIfTime() {
        double now = clock.seconds();
        if (MatchState.hive == Hive.RIGHT && now <= RIGHT_SHOT_LATEST_S) {
            return sequential(
                    setStage("shoot close flower -> RIGHT"),
                    follow(follower, leftFlowerToRightLaunch()),
                    robot.shoot());
        }
        if (MatchState.hive == Hive.LEFT && now <= LEFT_SHOT_LATEST_S) {
            return sequential(
                    setStage("shoot close flower -> LEFT"),
                    follow(follower, leftFlowerToCorridorHigh()),
                    follow(follower, corridorToFarFlower()),
                    follow(follower, farFlowerToLaunch()),
                    robot.shoot());
        }
        // No time: the routine's park goes from here to bottomPark (approach is below y 95, so the lower end)
        return setStage(String.format("no time to shoot (%.1f s): parking", now));
    }

    /**
     * Routes safely around the hive foot bar and flowers from wherever the robot ended up into the nearer end of the
     * Loading Zone ({@code poses.bottomPark} when coming from the audience side, {@code poses.topPark} from the rear).
     */
    Command parkFromCurrentPose() {
        Pose current = follower.pose();
        // Alliance.apply is its own inverse (180° rotation for Blue, identity for Red), giving Red-side coordinates
        Pose red = alliance.apply(current);
        List<Command> legs = new ArrayList<>();
        Pose from = current;

        if (red.y() >= 95.0) {
            if (red.x() > 36.0) {
                legs.add(follow(follower, line(from, parkTopApproach).linear(from, parkTopApproach)));
                from = parkTopApproach;
            }
            legs.add(follow(follower, line(from, poses.topPark).linear(from, poses.topPark)));
        } else {
            if (red.x() > 36.0 || red.x() < 20.0) {
                double safeY = Math.max(28.0, Math.min(alliance.apply(poses.bottomPark).y(), red.y()));
                Pose corridorEntry = poseFactory.of(CORRIDOR_X, safeY, 90);
                legs.add(follow(follower, line(from, corridorEntry).linear(from, corridorEntry)));
                from = corridorEntry;
            }
            if (red.y() < alliance.apply(poses.bottomPark).y() - 10.0) {
                legs.add(follow(follower, line(from, parkBottomApproach).linear(from, parkBottomApproach)));
                from = parkBottomApproach;
            }
            legs.add(follow(follower, line(from, poses.bottomPark).linear(from, poses.bottomPark)));
        }
        return sequential(legs.toArray(new Command[0]));
    }

    boolean timeToPark() {
        return clock.seconds() >= PARK_CUTOFF_S;
    }

    Command setStage(String name) {
        return instant(() -> stage = name);
    }

}
