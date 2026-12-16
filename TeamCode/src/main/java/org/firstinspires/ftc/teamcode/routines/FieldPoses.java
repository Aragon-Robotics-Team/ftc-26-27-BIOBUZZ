package org.firstinspires.ftc.teamcode.routines;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.core.Hive;
import org.firstinspires.ftc.teamcode.core.RobotConstants;

/**
 * Named field locations shared by the auto routines. Every routine gets one as {@code poses}, already
 * flipped for its alliance, so tuning a pose here changes it in every auto that uses it.
 *
 * Write poses for the red alliance (inches, degrees). A pose only one routine uses can stay in that routine.
 */
public class FieldPoses {
    /** Where the robot is placed at the start of the match. */
    public final Pose start;

    /** Robot starting at far corner of red alliance*/
    public final Pose farStart;
    /** Launch spot just in front of the start, where the preloads are shot. */
    public final Pose startLaunch;
    /** Edge of the garden, where the robot lines up to drive in and intake. */
    public final Pose gardenBorder;
    /** Inside the garden, at the end of the intake drive. */
    public final Pose gardenIntake;
    /** Back up to try again (Dec 12: one push left pollen in the garden, so the back-and-forth is back). */
    public final Pose gardenIntakeBack;
    /** After garden intake, adjust position to not hit flower */
    public final Pose adjustToPark;
    /** Bottom side of the loading zone. */
    public final Pose bottomPark;
    /** Top side of the loading zone. **/
    public final Pose topPark;

    /** Lines up to travel through the middle of the hive on the garden side of red. **/
    public final Pose gardenCenterLine;
    /**
     * Audience end of the drive under the hive, at flowerLaunch's sideways heading (0°): crossings (AutoRoutine
     * downUnderHive / upUnderHive) keep that heading the whole way under and only turn between here and
     * gardenCenterLine. Dec 12: turning under the hive hit its mounts. y = 36: the corners sweep about 11.8 in while
     * turning, and the hive's feet end at y = 51.5.
     */
    public final Pose underHiveAudienceEnd;
    /** Position to exit after pollen from flower is knocked out. **/
    public final Pose flowerLaunch;
    public final Pose flowerLaunchHeading;
    /** At the rear-wall flower, where the intake picks up its pollen. */
    public final Pose flowerIntake;
    /** Backed off the rear-wall flower, where the flower pollen is shot. */
    public final Pose flowerShoot;

    /**
     * Where to shoot into each cell from, out in front of its opening: startLaunch for the RIGHT (audience) cell, and
     * that spot mirrored across the hive's middle (y = 72 on red) for the LEFT (rear) one. Checked in the sim
     * (ChaseAndShootSimTest, SoloCarrySimTest).
     */
    public final Pose rightLaunch, leftLaunch;
    /** Back against the alliance wall on the second tile from the audience wall (A2), facing the field. */
    public final Pose allianceWallStart;
    // ARDUCAM DISABLED: only Solo Carry looked from here
//     /** Out from our garden corner, the ball camera on the garden's row of pollen. */
//     public final Pose gardenLook;

    /*
     * The flowers: every auto uses these three spots per flower, so tune them here only. Each visit
     * (AutoRoutine.intakeAtFlower) comes in through Approach, goes to Out, pushes in toward In (FLOWER_PUSH_MS at
     * most), holds there FLOWER_INTAKE_MS with the intake on, and backs out through Out to Approach. Routes to and
     * from a flower start and end at its Approach, which keeps them clear of the hive. Four / Three Cycle drop the
     * matchloader wedge at Out: Out keeps the lowered wedge's tip (ROBOT_LENGTH / 2 + 5 in ahead of center) about 1 in
     * clear of the flower's base.
     */
    /** Alliance-wall (close) flower: where routes to and from it start and end, clear of the hive. */
    public final Pose redLeftFlowerApproach;
    /** Alliance-wall (close) flower, column at y = 48: facing the wall, backed off it. */
    public final Pose redLeftFlowerOut;
    /** Alliance-wall flower: pushed in, front bumper at the flower's base. */
    public final Pose redLeftFlowerIn;
    /** Rear-wall (far) flower, facing the rear wall: where routes to and from it start and end, clear of the hive. */
    public final Pose redFarFlowerApproach;
    /** Rear-wall (far) flower, column at x = 48 to 48.6: facing the rear wall, backed off it. */
    public final Pose redFarFlowerOut;
    /** Rear-wall flower: pushed in (past where it can get to, so it keeps pressing until FLOWER_PUSH_MS). */
    public final Pose redFarFlowerIn;

    /** Where to shoot into a cell from (rightLaunch / leftLaunch). */
    public Pose launch(Hive cell) {
        return cell == Hive.RIGHT ? rightLaunch : leftLaunch;
    }

    public FieldPoses(PoseFactory poseFactory) {
        // Back against the audience wall. The poses down to topPark were tuned on the robot (Oct 30) from a start of
        // y = 5.0366, 4.2134 in short of where the robot really sits, so they're all 4.2134 in up from what was tuned:
        // the same moves on the field
        start = poseFactory.of(56.8946, RobotConstants.Field.WALL + RobotConstants.Field.ROBOT_LENGTH / 2, 90);
        farStart = poseFactory.of(12.5, 139.7, -90);
        startLaunch = poseFactory.of(56.8946, RobotConstants.Field.WALL + RobotConstants.Field.ROBOT_LENGTH / 2 + 0.2, 90);
        gardenBorder = poseFactory.of(9.577, 28.2910, -90);
        gardenIntake = poseFactory.of(9.561, 8.2993, -90);
        gardenIntakeBack = poseFactory.of(9.561, 15.2993, -90);
        adjustToPark = poseFactory.of(38.561, 24.2993, -90);
        bottomPark = poseFactory.of(14.5389, 96.1701, 0);
        topPark = poseFactory.of(14.4049, 124.6458, 0);
        gardenCenterLine = poseFactory.of(63.5, 25, 90);
        underHiveAudienceEnd = poseFactory.of(63.5, 36, 0);
        flowerLaunch = poseFactory.of(63.5, 135, 0);
        flowerLaunchHeading = poseFactory.of(59.808, 125, 0);
        flowerIntake = poseFactory.of(51, 131, 95);
        flowerShoot = poseFactory.of(56, 121, 95);
        rightLaunch = poseFactory.of(56, 20.219975, 90);
        leftLaunch = poseFactory.of(56, 144 - 20.219975, -90);
//         // The camera looks 20° left of the intake (RobotConstants.BallVision.YAW): heading = where to look - 20°
        allianceWallStart = poseFactory.of(RobotConstants.Field.WALL + RobotConstants.Field.ROBOT_LENGTH / 2, 36, 0);
//         gardenLook = poseFactory.of(30, 16, 190);
        // Dec 12, close flower: the old spots (y 60.8 to 70.4) were almost a tile off in y; the column is at y = 48.
        // x as the Dec 10 design: out at 22.5 (wedge tip 9.25, flower base at 7.6), in to 16
        redLeftFlowerApproach = poseFactory.of(23, 60.8, 180);
        redLeftFlowerOut = poseFactory.of(22.5, 48, 180);
        redLeftFlowerIn = poseFactory.of(16.0, 48, 180);
        // Dec 12, far flower: at x = 46.9 it missed to the left; moved 3 in right (+x, the robot's right facing the
        // rear wall). Out at y = 122 (wedge tip 135.25, flower base at 136.4), so the push in is short
        redFarFlowerApproach = poseFactory.of(46.5, 118.3, 90);
        redFarFlowerOut = poseFactory.of(50.0, 122.0, 90);
        redFarFlowerIn = poseFactory.of(50.0, 140, 90);
    }
}
