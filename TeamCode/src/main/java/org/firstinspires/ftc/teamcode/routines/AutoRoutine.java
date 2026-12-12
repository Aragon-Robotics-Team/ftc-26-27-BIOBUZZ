package org.firstinspires.ftc.teamcode.routines;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Intake.FLOWER_INTAKE_MS;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Intake.FLOWER_PUSH_MS;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Vision.AUTO_CROSS_BACK_LATEST_S;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Vision.AUTO_HIVE_DETECTION;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Vision.AUTO_HIVE_FRESH_S;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Vision.AUTO_HIVE_LOOK_MS;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Hive;
import org.firstinspires.ftc.teamcode.core.MatchState;
import org.firstinspires.ftc.teamcode.core.Robot;

/**
 * One autonomous routine. The Auto OpMode lets the drivers pick one from {@link Routines}, then runs it.
 *
 * Write every pose for the red alliance with {@link #poseFactory} (degrees). It rotates them 180° automatically
 * when blue is selected, so the same routine runs on both sides. Field locations several routines use live in
 * {@link FieldPoses}, available as {@link #poses}. Paths copied from tools/path-planner.html are pasted in as methods
 * (see {@link PlannedPath}).
 *
 * To add an auto: copy an existing routine, change its poses / paths / autoRoutine(), and add it to {@link Routines}.
 */
public abstract class AutoRoutine {
    protected final Robot robot;
    protected final Follower follower;
    protected final Alliance alliance;
    protected final PoseFactory poseFactory;
    protected final FieldPoses poses;
    /** Time since Auto started (routines are built in Auto.start()). */
    protected final ElapsedTime autoClock = new ElapsedTime();
    /** What shootUpCellFromFlowerSide last decided, for telemetry. */
    private String hiveCheck = null;
    private Hive lastFlowerSideShot = null;

    protected AutoRoutine(Robot robot, Alliance alliance) {
        this.robot = robot;
        this.follower = robot.drivebase.getFollower();
        this.alliance = alliance;
        this.poseFactory = PoseFactory.degrees().map(alliance::apply);
        this.poses = new FieldPoses(poseFactory);
    }

    /** Where the robot is placed at the start of the match. */
    public abstract Pose startPose();

    /** The whole auto as one command. */
    public abstract Command autoRoutine();

    // ARDUCAM DISABLED
//     /** Whether it chases pollen with the ball camera: then Auto opens the camera during init, once it's picked. */
//     public boolean usesBallVision() {
//         return false;
//     }

    /** Called once at the start, before the robot starts and autoRoutine() runs: e.g. to enable hive vision. */
    public void setUp() {}

    /** What it's doing, for the driver station during the match; null shows nothing. */
    public String status() {
        return hiveCheck;
    }

    /** The last flower-side hive check, for a routine's own status() to show; null before the first. */
    protected String hiveCheck() {
        return hiveCheck;
    }

    /**
     * Waits until the follower has driven past a marker of a planned path, e.g. to start the intake partway along it:
     * {@code deadline(follow(follower, path), sequential(passed(path, GARDEN_CYCLE_INTAKE_ON), robot.intake.intake()))}.
     * Also finishes if the follower is done with the path.
     */
    protected Command passed(Path path, PlannedPath.Marker marker) {
        boolean[] seen = {false};
        return waitUntil(() -> {
            if (follower.currentPath() != path) return seen[0];
            seen[0] = true;
            int segment = follower.pathIndex();
            return segment > marker.segment || (segment == marker.segment && follower.parametricCompletion() >= marker.t);
        });
    }

    /** A straight line from one pose to another, turning steadily from the one heading to the other. */
    protected static Path lineBetween(Pose from, Pose to) {
        return line(from, to).linear(from, to);
    }

    /**
     * Down the middle under the hive, flowerLaunch to gardenCenterLine: sideways (flowerLaunch's heading) the whole way
     * under, turning to gardenCenterLine's heading only once past the hive's feet (underHiveAudienceEnd). Dec 12:
     * turning while under it hit the hive's mounts.
     */
    protected Command downUnderHive() {
        return sequential(
                follow(follower, lineBetween(poses.flowerLaunch, poses.underHiveAudienceEnd)),
                follow(follower, lineBetween(poses.underHiveAudienceEnd, poses.gardenCenterLine)));
    }

    /** {@link #downUnderHive()} the other way: turn sideways before going under, gardenCenterLine to flowerLaunch. */
    protected Command upUnderHive() {
        return sequential(
                follow(follower, lineBetween(poses.gardenCenterLine, poses.underHiveAudienceEnd)),
                follow(follower, lineBetween(poses.underHiveAudienceEnd, poses.flowerLaunch)));
    }

    /**
     * Intake a flower's pollen (FieldPoses' Approach / Out / In for it), from and back to its Approach spot: to Out,
     * push in toward In for up to FLOWER_PUSH_MS (In is past where the robot can get to), hold there FLOWER_INTAKE_MS
     * with the intake on, back out to Out, then to Approach.
     */
    protected Command intakeAtFlower(Pose approach, Pose out, Pose in) {
        return intakeAtFlower(approach, out, in, instant(() -> {}), instant(() -> {}));
    }

    /** {@link #intakeAtFlower(Pose, Pose, Pose)}, running {@code atOut} at Out before the push, {@code leaving} after. */
    protected Command intakeAtFlower(Pose approach, Pose out, Pose in, Command atOut, Command leaving) {
        return sequential(
                robot.intake.intake(),
                follow(follower, lineBetween(approach, out)),
                atOut,
                follow(follower, lineBetween(out, in)).raceWith(waitMs((long) FLOWER_PUSH_MS)),
                waitMs((long) FLOWER_INTAKE_MS),
                follow(follower, lineBetween(in, out)),
                leaving,
                follow(follower, lineBetween(out, approach))
        );
    }

    /**
     * The volley from the flower-side launch spot (flowerLaunchHeading, where the robot must be), into the LEFT cell if
     * it's up, else across the field into RIGHT. Looks up to AUTO_HIVE_LOOK_MS for the LEFT cell's tags (the turret is
     * on the up cell, and the shot waits for the aim anyway):
     * <ul>
     *   <li>the camera reads the LEFT cell's tags as up: shoot here.</li>
     *   <li>the camera reads RIGHT up (MatchState.hive), or no LEFT tags read up: the volley before didn't tip the hive. A down
     *       cell's tags face away, so seeing none is the sign. Down the middle to rightLaunch, shoot RIGHT,
     *       {@code afterRightShot}, then back up the middle to here; or, past AUTO_CROSS_BACK_LATEST_S, park at
     *       bottomPark and stay there.</li>
     *   <li>hive detection off, or the camera hasn't seen any of our tags all match (not working): shoot here, the old
     *       assumption.</li>
     * </ul>
     */
    protected Command shootUpCellFromFlowerSide(Command afterRightShot) {
        return shootUpCellFromFlowerSide(afterRightShot, true);
    }

    /**
     * {@link #shootUpCellFromFlowerSide(Command)}; with {@code comeBack} false, after a RIGHT shot it ends there at
     * rightLaunch (no crossing back, no parking) and the routine carries on from there: for one whose next stop is
     * on the audience side. {@link #lastFlowerSideShot()} says which cell it shot.
     */
    protected Command shootUpCellFromFlowerSide(Command afterRightShot, boolean comeBack) {
        return sequential(
                waitUntil(() -> MatchState.hive == Hive.RIGHT || robot.hiveVision.secondsSinceReadUp(Hive.LEFT) < AUTO_HIVE_FRESH_S)
                        .raceWith(waitMs((long) AUTO_HIVE_LOOK_MS)),
                lazy(() -> {
                    boolean cameraWorking = AUTO_HIVE_DETECTION && robot.hiveVision.isAvailable()
                            && (robot.hiveVision.secondsSinceSeen(Hive.LEFT) < 1e6
                            || robot.hiveVision.secondsSinceSeen(Hive.RIGHT) < 1e6);
                    boolean leftSeen = robot.hiveVision.secondsSinceReadUp(Hive.LEFT) < AUTO_HIVE_FRESH_S;
                    if (!cameraWorking) {
                        hiveCheck = "hive check: no camera, assuming LEFT up";
                        lastFlowerSideShot = Hive.LEFT;
                        return robot.shoot();
                    }
                    if (MatchState.hive == Hive.LEFT && leftSeen) {
                        hiveCheck = "hive check: LEFT up (tags seen), shooting here";
                        lastFlowerSideShot = Hive.LEFT;
                        return robot.shoot();
                    }
                    hiveCheck = MatchState.hive == Hive.RIGHT ? "hive check: camera reads RIGHT up, crossing"
                            : "hive check: no LEFT tags, RIGHT must be up, crossing";
                    lastFlowerSideShot = Hive.RIGHT;
                    return shootRightAcrossTheField(afterRightShot, comeBack);
                })
        );
    }

    /** {@link #shootUpCellFromFlowerSide(Command)} with nothing extra after a RIGHT shot. */
    protected Command shootUpCellFromFlowerSide() {
        return shootUpCellFromFlowerSide(instant(() -> {}));
    }

    /** Which cell the last shootUpCellFromFlowerSide shot (LEFT from the flower side, RIGHT across); null before. */
    protected Hive lastFlowerSideShot() {
        return lastFlowerSideShot;
    }

    private Command shootRightAcrossTheField(Command afterRightShot, boolean comeBack) {
        return sequential(
                robot.setHive(Hive.RIGHT),
                follow(follower, lineBetween(poses.flowerLaunchHeading, poses.flowerLaunch)),
                // Sideways under the hive, turning only once out (it hit the hive's mounts turning under it)
                downUnderHive(),
                follow(follower, lineBetween(poses.gardenCenterLine, poses.rightLaunch)),
                robot.shoot(),
                afterRightShot,
                lazy(() -> {
                    if (!comeBack) {
                        hiveCheck = "hive check: shot RIGHT, staying on the audience side";
                        return instant(() -> {});
                    }
                    if (autoClock.seconds() > AUTO_CROSS_BACK_LATEST_S) {
                        hiveCheck = "hive check: shot RIGHT, too late to go back: parked";
                        return sequential(
                                follow(follower, lineBetween(poses.rightLaunch, poses.bottomPark)),
                                waitUntil(() -> false)); // the rest of the routine doesn't run
                    }
                    hiveCheck = "hive check: shot RIGHT, back to the flower side";
                    return sequential(
                            follow(follower, lineBetween(poses.rightLaunch, poses.gardenCenterLine)),
                            upUnderHive(),
                            follow(follower, lineBetween(poses.flowerLaunch, poses.flowerLaunchHeading)));
                })
        );
    }
}
