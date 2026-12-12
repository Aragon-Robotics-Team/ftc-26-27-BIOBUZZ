package org.firstinspires.ftc.teamcode.routines;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Intake.FLOWER_INTAKE_MS;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Intake.FLOWER_PUSH_MS;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.core.Alliance;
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
        return null;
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
}
