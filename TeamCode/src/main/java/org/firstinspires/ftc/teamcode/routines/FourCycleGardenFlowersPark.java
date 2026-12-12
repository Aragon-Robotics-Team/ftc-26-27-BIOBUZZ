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

import org.firstinspires.ftc.teamcode.core.AimCorrection;
import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Hive;
import org.firstinspires.ftc.teamcode.core.MatchState;
import org.firstinspires.ftc.teamcode.core.Robot;
import org.firstinspires.ftc.teamcode.core.RobotConstants;

import java.util.ArrayList;
import java.util.List;

/**
 * 4-cycle solo routine. It uses the shared {@link FieldPoses} (as {@code poses}) wherever another auto has the same
 * spot, so tuning one there tunes it here too; only the alliance-wall corridor poses are this routine's own.
 * <ol>
 *   <li>From {@code start}, drive to {@code startLaunch} and shoot the preloads into the RIGHT cell (Tip #1, LEFT cell
 *       now up).</li>
 *   <li>{@code gardenBorder} → {@code gardenIntake} to intake the garden pollen in one push, then back out to
 *       {@code gardenBorder}.</li>
 *   <li>Drive up the alliance-wall (left) corridor (x = 31, clear of the hive foot bar and loading zone), past
 *       {@code redFarFlowerApproach} to {@code flowerLaunchHeading}, and shoot the garden pollen into LEFT.</li>
 *   <li>Back to {@code redFarFlowerApproach}, lower the matchloader wedge, push in to {@code redFarFlowerIn} to intake
 *       the rear flower's pollen, back out, raise it, and shoot from {@code flowerLaunchHeading} into LEFT (Tip #2,
 *       RIGHT cell now up).</li>
 *   <li>Check HiveVision / Limelight tags for Tip #2 (falling back to assuming a tip if no tags were seen).</li>
 *   <li>Down the left corridor to {@code redLeftFlowerApproach}, lower the matchloader wedge, and go Out → In to
 *       intake the alliance-wall flower's pollen, then back out to {@code redLeftFlowerBackout}.</li>
 *   <li>Shoot those pollen into whichever cell is up: {@code rightLaunch} for RIGHT (normal), or back up to
 *       {@code flowerLaunchHeading} for LEFT if Tip #2 did not happen.</li>
 *   <li>Park in the loading zone ({@code bottomPark} from the audience side, {@code topPark} from the rear side). A
 *       26.5 s clock guard cuts the cycles short if needed so the robot still parks before 30 s.</li>
 * </ol>
 */
public class FourCycleGardenFlowersPark extends AutoRoutine {
    // ---- Tunable geometry & timing constants ----
    /** x of the alliance-wall transit corridor (clear of the left flower, loading zone and hive foot bar). */
    static final double CORRIDOR_X = 31.0;

    private static final double PARK_CUTOFF_S = 26.5;
    static final long GARDEN_PUSH_TIMEOUT_MS = 1200;
    static final long GARDEN_DWELL_MS = 350;
    static final long MATCHLOADER_DROP_MS = 200;
    static final long FLOWER_PUSH_TIMEOUT_MS = 900;
    static final long FLOWER_DWELL_MS = 500;
    // Tip #2 check after the second rear-flower volley: if Limelight saw LEFT tags freshly before shooting, wait up to
    // TIP_CHECK_MS for HiveVision to flip or LEFT tags to disappear for TAGS_GONE_S (tags swing away on a tip).
    private static final long TIP_CHECK_MS = 700;
    private static final double TAGS_FRESH_BEFORE_SHOT_S = 2.0;
    private static final double TAGS_GONE_S = 0.5;

    // ---- This routine's own Red-side poses (rotated 180° for Blue by poseFactory); the rest come from poses ----
    // Left (alliance-wall) transit corridor: x = 31 clears left flower, loading zone (x <= 12.9), and Red Hive foot
    // bar (x >= 47.25).
    private final Pose corridorLow;
    private final Pose corridorHigh;
    private final Pose corridorHighForLeft;

    // Corridor spots level with the loading zone park spots, to come across to them square
    private final Pose parkBottomApproach;
    private final Pose parkTopApproach;

    private final ElapsedTime clock = new ElapsedTime();
    private String stage = "init";
    private boolean sawLeftTagsAtRear = false;

    public FourCycleGardenFlowersPark(Robot robot, Alliance alliance) {
        super(robot, alliance);

        corridorLow = poseFactory.of(CORRIDOR_X, 32.0, 90);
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
        robot.hiveVision.setEnabled(true);
        clock.reset();
    }

    @Override
    public String status() {
        return stage;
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

    Path gardenBackOut() {
        return line(poses.gardenIntake, poses.gardenBorder).linear(poses.gardenIntake, poses.gardenBorder);
    }

    Path gardenToCorridorLow() {
        return line(poses.gardenBorder, corridorLow).linear(poses.gardenBorder, corridorLow);
    }

    Path corridorUp() {
        return line(corridorLow, corridorHigh).linear(corridorLow, corridorHigh);
    }

    Path corridorToFarFlowerApproach() {
        return line(corridorHigh, poses.redFarFlowerApproach).linear(corridorHigh, poses.redFarFlowerApproach);
    }

    Path farFlowerApproachToLaunch() {
        return line(poses.redFarFlowerApproach, poses.flowerLaunchHeading)
                .linear(poses.redFarFlowerApproach, poses.flowerLaunchHeading);
    }

    Path launchToFarFlowerApproach() {
        return line(poses.flowerLaunchHeading, poses.redFarFlowerApproach)
                .linear(poses.flowerLaunchHeading, poses.redFarFlowerApproach);
    }

    Path intoFarFlower() {
        return line(poses.redFarFlowerApproach, poses.redFarFlowerIn).linear(poses.redFarFlowerApproach, poses.redFarFlowerIn);
    }

    Path outOfFarFlower() {
        return line(poses.redFarFlowerIn, poses.redFarFlowerApproach).linear(poses.redFarFlowerIn, poses.redFarFlowerApproach);
    }

    private Path launchToCorridor() {
        return line(poses.flowerLaunchHeading, corridorHighForLeft).linear(poses.flowerLaunchHeading, corridorHighForLeft);
    }

    private Path corridorToLeftFlower() {
        return line(corridorHighForLeft, poses.redLeftFlowerApproach).linear(corridorHighForLeft, poses.redLeftFlowerApproach);
    }

    private Path toLeftFlower() {
        return line(poses.redLeftFlowerApproach, poses.redLeftFlowerOut).linear(poses.redLeftFlowerApproach, poses.redLeftFlowerOut);
    }

    private Path intoLeftFlower() {
        return line(poses.redLeftFlowerOut, poses.redLeftFlowerIn).linear(poses.redLeftFlowerOut, poses.redLeftFlowerIn);
    }

    private Path leftFlowerBackout() {
        return line(poses.redLeftFlowerIn, poses.redLeftFlowerBackout).linear(poses.redLeftFlowerIn, poses.redLeftFlowerBackout);
    }

    private Path leftFlowerToRightLaunch() {
        return line(poses.redLeftFlowerBackout, poses.rightLaunch).linear(poses.redLeftFlowerBackout, poses.rightLaunch);
    }

    private Path leftFlowerToCorridorHigh() {
        return line(poses.redLeftFlowerBackout, corridorHigh).linear(poses.redLeftFlowerBackout, corridorHigh);
    }

    @Override
    public Command autoRoutine() {
        Command cycles = sequential(
                // 1. Preloads from startLaunch (Tip #1)
                setStage("preloads"),
                follow(follower, startToLaunch()),
                robot.shoot(),
                // Use setHive (not flipHive) so HiveVision applies its manual holdoff while the hive finishes tipping
                robot.setHive(Hive.LEFT),

                // 2. Garden pickup (nose-in, one push)
                setStage("garden"),
                robot.intake.intake(),
                follow(follower, launchToGarden()),
                follow(follower, gardenPushIn()).raceWith(waitMs(GARDEN_PUSH_TIMEOUT_MS)),
                waitMs(GARDEN_DWELL_MS),
                follow(follower, gardenBackOut()),

                // 3. Up the alliance-wall corridor, past the far flower's approach spot, to the flower-side launch spot
                setStage("to rear flower"),
                follow(follower, gardenToCorridorLow()),
                follow(follower, corridorUp()),
                follow(follower, corridorToFarFlowerApproach()),
                follow(follower, farFlowerApproachToLaunch()),

                // 4. Shoot the garden pollen into LEFT (still up assuming idle partner)
                setStage("shoot garden -> LEFT"),
                robot.shoot(),

                // 5. Back to the approach spot, lower matchloader wedge, intake the rear flower, back out, raise wedge
                setStage("rear flower intake"),
                robot.intake.intake(),
                follow(follower, launchToFarFlowerApproach()),
                robot.matchloader.down(),
                waitMs(MATCHLOADER_DROP_MS),
                follow(follower, intoFarFlower()).raceWith(waitMs(FLOWER_PUSH_TIMEOUT_MS)),
                waitMs(FLOWER_DWELL_MS),
                follow(follower, outOfFarFlower()),
                robot.matchloader.up(),
                follow(follower, farFlowerApproachToLaunch()),

                // 6. Shoot the rear-flower pollen into LEFT (Tip #2) and verify tip with HiveVision
                setStage("shoot rear flower -> LEFT"),
                instant(() -> sawLeftTagsAtRear = leftTagsFresh(TAGS_FRESH_BEFORE_SHOT_S)),
                robot.shoot(),
                setStage("check tip #2"),
                lazy(this::resolveTipAfterRearVolley),

                // 7. Down the alliance-wall corridor to the left flower, intake its pollen with matchloader wedge
                setStage("to left flower"),
                follow(follower, launchToCorridor()),
                follow(follower, corridorToLeftFlower()),
                setStage("left flower intake"),
                robot.intake.intake(),
                robot.matchloader.down(),
                waitMs(MATCHLOADER_DROP_MS),
                follow(follower, toLeftFlower()),
                follow(follower, intoLeftFlower()).raceWith(waitMs(FLOWER_PUSH_TIMEOUT_MS)),
                waitMs(FLOWER_DWELL_MS),
                follow(follower, leftFlowerBackout()),
                robot.matchloader.up(),

                // 8. Shoot left-flower pollen into whichever cell is up (RIGHT normally, LEFT fallback if Tip #2 missed)
                lazy(this::shootLeftFlowerIntoUpCell)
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
     * Checks whether the second rear-side volley tipped the LEFT cell. If the Limelight saw LEFT cell tags before the
     * shot, waits briefly for either HiveVision to flip MatchState.hive to RIGHT or the LEFT tags to disappear (the
     * cell tilts away on a tip). If LEFT tags stay actively visible, keeps LEFT so the left-flower volley finishes the
     * tip; if no Limelight tags were seen, falls back to assuming Tip #2 succeeded (RIGHT up).
     */
    private Command resolveTipAfterRearVolley() {
        if (!sawLeftTagsAtRear) {
            return robot.setHive(Hive.RIGHT);
        }
        return sequential(
                waitUntil(this::leftCellTipped).raceWith(waitMs(TIP_CHECK_MS)),
                lazy(() -> {
                    if (leftCellTipped()) {
                        return MatchState.hive == Hive.RIGHT ? instant(() -> {}) : robot.setHive(Hive.RIGHT);
                    }
                    // LEFT cell tags are still steadily in view: Tip #2 did not happen
                    return instant(() -> {});
                })
        );
    }

    private boolean leftCellTipped() {
        return MatchState.hive == Hive.RIGHT || !leftTagsFresh(TAGS_GONE_S);
    }

    private boolean leftTagsFresh(double maxAgeS) {
        if (!RobotConstants.Vision.AIM_FROM_TAGS || !robot.hiveVision.isAvailable()) return false;
        AimCorrection aim = robot.hiveVision.getAimCorrection();
        double updated = aim.updated(Hive.LEFT);
        return !Double.isNaN(updated) && (nowS() - updated) < maxAgeS;
    }

    private Command shootLeftFlowerIntoUpCell() {
        if (MatchState.hive == Hive.LEFT) {
            return sequential(
                    setStage("fallback -> LEFT"),
                    follow(follower, leftFlowerToCorridorHigh()),
                    follow(follower, corridorToFarFlowerApproach()),
                    follow(follower, farFlowerApproachToLaunch()),
                    robot.shoot()
            );
        }
        return sequential(
                setStage("shoot left flower -> RIGHT"),
                follow(follower, leftFlowerToRightLaunch()),
                robot.shoot()
        );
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

    private static double nowS() {
        return System.nanoTime() / 1e9;
    }
}
