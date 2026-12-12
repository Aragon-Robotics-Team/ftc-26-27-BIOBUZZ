package org.firstinspires.ftc.teamcode.routines;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.ROBOT_LENGTH;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.ROBOT_WIDTH;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Field.WALL;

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
 * 4-cycle solo routine (Dec 10 geometry: 16.9 in wide x 16.5 in long, wedge matchloader extends 5.0 in past front bumper):
 * <ol>
 *   <li>Start sideways against the audience wall (heading 180°, front bumper on the B1/C1 tile seam, x = 56.25, y = 9.7)
 *       and shoot the 4 preloads into the RIGHT cell (3 staged nectar + 4 pollen → Tip #1, LEFT cell now up).</li>
 *   <li>Pull off the wall and intake the 4 garden pollen nose-in (-90°), with a quick back-out and second push for the
 *       corner ball.</li>
 *   <li>Drive up the alliance-wall (left) corridor (x = 31, clear of the hive foot bar and loading zone) to the
 *       opposite (rear-wall) flower, facing straight in (heading 90°).</li>
 *   <li>Shoot the 4 garden pollen into LEFT, lower the matchloader wedge and intake the 4 rear-flower pollen, pull back
 *       and shoot them into LEFT (4 + 4 → Tip #2, RIGHT cell now up).</li>
 *   <li>Check HiveVision / Limelight tags for Tip #2 (falling back to assuming a tip if no tags were seen).</li>
 *   <li>Drive down the left corridor to the alliance-wall (left) flower, lower the matchloader wedge and intake its 4
 *       pollen.</li>
 *   <li>Shoot those 4 pollen into whichever cell is up: audience launch spot for RIGHT (normal), or back to the rear
 *       flower launch spot for LEFT if Tip #2 did not happen.</li>
 *   <li>Park in the loading zone (audience end from the audience side, rear end from the rear side). A 26.5 s clock
 *       guard cuts the cycles short if needed so the robot still parks before 30 s.</li>
 * </ol>
 */
public class FourCycleGardenFlowersPark extends AutoRoutine {
    // ---- Tunable geometry & timing constants (Dec 10) ----
    /** Distance the lowered matchloader wedge extends past the front bumper (inches). */
    static final double MATCHLOADER_EXTEND = 5.0;
    static final double CORRIDOR_X = 31.0;
    static final double REAR_FLOWER_X = 48.0;
    static final double REAR_FLOWER_FRONT_Y = 136.4;
    static final double LEFT_FLOWER_Y = 48.0;
    static final double LEFT_FLOWER_FRONT_X = 7.6;
    static final double AUDIENCE_LAUNCH_X = 52.0;
    static final double AUDIENCE_LAUNCH_Y = 20.0;
    static final double PARK_BOTTOM_Y = 96.5;
    static final double PARK_TOP_Y = 116.0;

    static double startX() { return 48.0 + ROBOT_LENGTH / 2; }
    static double startY() { return WALL + ROBOT_WIDTH / 2; }
    static double matchloaderReach() { return ROBOT_LENGTH / 2 + MATCHLOADER_EXTEND; }
    static double rearFlowerShootY() { return REAR_FLOWER_FRONT_Y - matchloaderReach() - 1.15; }
    static double rearFlowerInY() { return (144 - WALL - 1.5) - matchloaderReach(); }
    static double leftFlowerApproachX() { return LEFT_FLOWER_FRONT_X + matchloaderReach() + 1.65; }
    static double leftFlowerInX() { return (WALL + 1.5) + matchloaderReach(); }
    static double parkX() { return WALL + ROBOT_LENGTH / 2 + 1.5; }

    private static final double PARK_CUTOFF_S = 26.5;
    private static final long GARDEN_PUSH1_TIMEOUT_MS = 1200;
    private static final long GARDEN_DWELL1_MS = 350;
    private static final long GARDEN_PUSH2_TIMEOUT_MS = 1000;
    private static final long GARDEN_DWELL2_MS = 250;
    private static final long MATCHLOADER_DROP_MS = 200;
    private static final long FLOWER_PUSH_TIMEOUT_MS = 900;
    private static final long FLOWER_DWELL_MS = 500;
    // Tip #2 check after the second rear-flower volley: if Limelight saw LEFT tags freshly before shooting, wait up to
    // TIP_CHECK_MS for HiveVision to flip or LEFT tags to disappear for TAGS_GONE_S (tags swing away on a tip).
    private static final long TIP_CHECK_MS = 700;
    private static final double TAGS_FRESH_BEFORE_SHOT_S = 2.0;
    private static final double TAGS_GONE_S = 0.5;

    // ---- Tunable Red-side poses (Dec 10; rotated 180° for Blue by poseFactory) ----
    // Sideways against audience wall, intake pointing toward garden (180°), front bumper on B1/C1 seam (x = 48.0).
    // Turret points at RIGHT cell (56.25, 56.3) at -90° robot-relative, distance 46.6 in.
    private final Pose startSideways;
    private final Pose wallPullOffControl;

    // Garden pickup (nose-in at -90°, left edge 0.5 in off red wall)
    private final Pose gardenApproach;
    private final Pose gardenIntake;
    private final Pose gardenIntakeBack;

    // Left (alliance-wall) transit corridor: x = 31 clears left flower (x <= 7.6), loading zone (x <= 12.9),
    // and Red Hive foot bar (x >= 47.25) with >= 7.8 in margin on both sides.
    private final Pose corridorLow;
    private final Pose corridorHigh;
    private final Pose corridorHighForLeft;

    // Opposite (rear-wall) flower (flower box x = 45.3..51.9, y = 136.4..143.8, center y = 139.25).
    // Straight nose-in (90°): at x = 48, y = 122, turret aims at LEFT cell (56.25, 87.7) at ~-166.5° (~13.5° inside
    // the -180° right hard stop — keep x <= 51 if tuning so it doesn't cross -180°). Lowered wedge tip reaches
    // y + 13.25 = 135.25 (1.15 in clear of flower base) before driving in to y = 128.0 (wedge tip at 141.25).
    private final Pose rearFlowerShoot;
    private final Pose rearFlowerIn;

    // Alliance-wall (left) flower (flower box x = 0.2..7.6, y = 45.3..51.9, center x = 4.75).
    // At x = 22.5, lowered wedge tip reaches x - 13.25 = 9.25 (1.65 in clear of flower base) before driving in
    // to x = 16.0 (front bumper at 7.75, 5.0 in wedge spanning 7.75..2.75 directly under the flower center).
    private final Pose leftFlowerApproach;
    private final Pose leftFlowerIn;

    // Audience-side launch spot for the left-flower volley when Tip #2 flipped the hive back to RIGHT.
    // Distance to RIGHT cell (56.25, 56.3) is 36.5 in, turret angle ~-7°.
    private final Pose audienceLaunch;

    // Loading zone park spots (loading zone x = 1.4..12.9, y = 95.9..118.6), rear bumper 1.5 in off red wall.
    private final Pose parkBottomApproach;
    private final Pose parkBottom;
    private final Pose parkTopApproach;
    private final Pose parkTop;

    private final ElapsedTime clock = new ElapsedTime();
    private String stage = "init";
    private boolean sawLeftTagsAtRear = false;

    public FourCycleGardenFlowersPark(Robot robot, Alliance alliance) {
        super(robot, alliance);

        double wallSideCenter = startY();                   // 9.7 in
        double wallEndCenter = WALL + ROBOT_LENGTH / 2;     // 9.5 in
        double gardenX = wallSideCenter + 0.5;              // 10.2 in

        startSideways = poseFactory.of(startX(), wallSideCenter, 180); // (56.25, 9.7, 180°)
        wallPullOffControl = poseFactory.of(42.0, 24.0, 180);

        gardenApproach = poseFactory.of(gardenX, 28.0, -90);
        gardenIntake = poseFactory.of(gardenX, wallEndCenter + 2.0, -90); // y = 11.5 (bumper 2 in off wall)
        gardenIntakeBack = poseFactory.of(gardenX, 23.0, -90);

        corridorLow = poseFactory.of(CORRIDOR_X, 32.0, 90);
        corridorHigh = poseFactory.of(CORRIDOR_X, 118.0, 90);
        corridorHighForLeft = poseFactory.of(CORRIDOR_X, 118.0, 180);

        // Rear flower front face at y = 136.4, rear wall at 144 - WALL = 142.75
        rearFlowerShoot = poseFactory.of(REAR_FLOWER_X, rearFlowerShootY(), 90); // y = 122.0
        rearFlowerIn = poseFactory.of(REAR_FLOWER_X, rearFlowerInY(), 90);       // y = 128.0

        // Left flower front face at x = 7.6, red alliance wall at WALL = 1.25
        leftFlowerApproach = poseFactory.of(leftFlowerApproachX(), LEFT_FLOWER_Y, 180); // x = 22.5
        leftFlowerIn = poseFactory.of(leftFlowerInX(), LEFT_FLOWER_Y, 180);             // x = 16.0

        audienceLaunch = poseFactory.of(AUDIENCE_LAUNCH_X, AUDIENCE_LAUNCH_Y, 90);

        parkBottomApproach = poseFactory.of(CORRIDOR_X, PARK_BOTTOM_Y, 0);
        parkBottom = poseFactory.of(parkX(), PARK_BOTTOM_Y, 0);
        parkTopApproach = poseFactory.of(CORRIDOR_X, PARK_TOP_Y, 0);
        parkTop = poseFactory.of(parkX(), PARK_TOP_Y, 0);
    }

    @Override
    public Pose startPose() {
        return startSideways;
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

    private Path startToGarden() {
        // Curved pull-off so the robot clears the audience wall before its corners swing during the 90° turn
        return curve(startSideways, wallPullOffControl, gardenApproach).linear(startSideways, gardenApproach);
    }

    private Path gardenPushIn() {
        return line(gardenApproach, gardenIntake).linear(gardenApproach, gardenIntake);
    }

    private Path gardenBackOut() {
        return line(gardenIntake, gardenIntakeBack).linear(gardenIntake, gardenIntakeBack);
    }

    private Path gardenPushIn2() {
        return line(gardenIntakeBack, gardenIntake).linear(gardenIntakeBack, gardenIntake);
    }

    private Path gardenToCorridorLow() {
        return line(gardenIntakeBack, corridorLow).linear(gardenIntakeBack, corridorLow);
    }

    private Path corridorUp() {
        return line(corridorLow, corridorHigh).linear(corridorLow, corridorHigh);
    }

    private Path corridorToRearFlower() {
        return line(corridorHigh, rearFlowerShoot).linear(corridorHigh, rearFlowerShoot);
    }

    private Path intoRearFlower() {
        return line(rearFlowerShoot, rearFlowerIn).linear(rearFlowerShoot, rearFlowerIn);
    }

    private Path outOfRearFlower() {
        return line(rearFlowerIn, rearFlowerShoot).linear(rearFlowerIn, rearFlowerShoot);
    }

    private Path rearFlowerToCorridor() {
        return line(rearFlowerShoot, corridorHighForLeft).linear(rearFlowerShoot, corridorHighForLeft);
    }

    private Path corridorToLeftFlower() {
        return line(corridorHighForLeft, leftFlowerApproach).linear(corridorHighForLeft, leftFlowerApproach);
    }

    private Path intoLeftFlower() {
        return line(leftFlowerApproach, leftFlowerIn).linear(leftFlowerApproach, leftFlowerIn);
    }

    private Path outOfLeftFlower() {
        return line(leftFlowerIn, leftFlowerApproach).linear(leftFlowerIn, leftFlowerApproach);
    }

    private Path leftFlowerToAudienceLaunch() {
        return line(leftFlowerApproach, audienceLaunch).linear(leftFlowerApproach, audienceLaunch);
    }

    private Path leftFlowerToCorridorHigh() {
        return line(leftFlowerApproach, corridorHigh).linear(leftFlowerApproach, corridorHigh);
    }

    @Override
    public Command autoRoutine() {
        Command cycles = sequential(
                // 1. Preloads from sideways start against audience wall (3 staged nectar + 4 pollen → Tip #1)
                setStage("preloads"),
                robot.shoot(),
                // Use setHive (not flipHive) so HiveVision applies its manual holdoff while the hive finishes tipping
                robot.setHive(Hive.LEFT),

                // 2. Garden pickup (nose-in with quick second push for the corner pollen)
                setStage("garden"),
                robot.intake.intake(),
                follow(follower, startToGarden()),
                follow(follower, gardenPushIn()).raceWith(waitMs(GARDEN_PUSH1_TIMEOUT_MS)),
                waitMs(GARDEN_DWELL1_MS),
                follow(follower, gardenBackOut()),
                follow(follower, gardenPushIn2()).raceWith(waitMs(GARDEN_PUSH2_TIMEOUT_MS)),
                waitMs(GARDEN_DWELL2_MS),
                follow(follower, gardenBackOut()),

                // 3. Up the alliance-wall corridor to the opposite (rear-wall) flower
                setStage("to rear flower"),
                follow(follower, gardenToCorridorLow()),
                follow(follower, corridorUp()),
                follow(follower, corridorToRearFlower()),

                // 4. Shoot the 4 garden pollen into LEFT (4 pollen in LEFT, still up assuming idle partner)
                setStage("shoot garden -> LEFT"),
                robot.shoot(),

                // 5. Lower matchloader wedge, intake 4 pollen from rear flower, pull back and raise wedge
                setStage("rear flower intake"),
                robot.intake.intake(),
                robot.matchloader.down(),
                waitMs(MATCHLOADER_DROP_MS),
                follow(follower, intoRearFlower()).raceWith(waitMs(FLOWER_PUSH_TIMEOUT_MS)),
                waitMs(FLOWER_DWELL_MS),
                follow(follower, outOfRearFlower()),
                robot.matchloader.up(),

                // 6. Shoot the 4 rear-flower pollen into LEFT (4 + 4 → Tip #2) and verify tip with HiveVision
                setStage("shoot rear flower -> LEFT"),
                instant(() -> sawLeftTagsAtRear = leftTagsFresh(TAGS_FRESH_BEFORE_SHOT_S)),
                robot.shoot(),
                setStage("check tip #2"),
                lazy(this::resolveTipAfterRearVolley),

                // 7. Down the alliance-wall corridor to the left flower, intake its 4 pollen with matchloader wedge
                setStage("to left flower"),
                follow(follower, rearFlowerToCorridor()),
                follow(follower, corridorToLeftFlower()),
                setStage("left flower intake"),
                robot.intake.intake(),
                robot.matchloader.down(),
                waitMs(MATCHLOADER_DROP_MS),
                follow(follower, intoLeftFlower()).raceWith(waitMs(FLOWER_PUSH_TIMEOUT_MS)),
                waitMs(FLOWER_DWELL_MS),
                follow(follower, outOfLeftFlower()),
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
                    follow(follower, corridorToRearFlower()),
                    robot.shoot()
            );
        }
        return sequential(
                setStage("shoot left flower -> RIGHT"),
                follow(follower, leftFlowerToAudienceLaunch()),
                robot.shoot()
        );
    }

    /**
     * Routes safely around the hive foot bar and flowers from wherever the robot ended up into the nearer end of the
     * Loading Zone (bottom/audience end when coming from the audience side, top/rear end when coming from the rear).
     */
    private Command parkFromCurrentPose() {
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
            legs.add(follow(follower, line(from, parkTop).linear(from, parkTop)));
        } else {
            if (red.x() > 36.0 || red.x() < 20.0) {
                double safeY = Math.max(28.0, Math.min(96.5, red.y()));
                Pose corridorEntry = poseFactory.of(31.0, safeY, 90);
                legs.add(follow(follower, line(from, corridorEntry).linear(from, corridorEntry)));
                from = corridorEntry;
            }
            if (red.y() < 86.0) {
                legs.add(follow(follower, line(from, parkBottomApproach).linear(from, parkBottomApproach)));
                from = parkBottomApproach;
            }
            legs.add(follow(follower, line(from, parkBottom).linear(from, parkBottom)));
        }
        return sequential(legs.toArray(new Command[0]));
    }

    private boolean timeToPark() {
        return clock.seconds() >= PARK_CUTOFF_S;
    }

    private Command setStage(String name) {
        return instant(() -> stage = name);
    }

    private static double nowS() {
        return System.nanoTime() / 1e9;
    }
}
