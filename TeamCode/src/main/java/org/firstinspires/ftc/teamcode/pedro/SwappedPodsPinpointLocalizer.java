package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The Pinpoint with its two pod cables in each other's ports: the strafe pod on the X port, the forward pod on Y.
 * Fixes it in code instead of moving the cables.
 *
 * The Pinpoint still does the odometry on its own chip; it just believes the pods are the other way round. With the
 * pod directions set so that the X port counts up when the robot moves RIGHT and the Y port counts up when it moves
 * FORWARD, every move the chip adds up is the real one turned 90° left. Heading comes from the Pinpoint's IMU, so it is
 * right, and turning a move by a fixed angle before or after turning it by the heading is the same thing. So the
 * chip's whole position is the real one turned 90° left about the origin, and turning it back 90° right gives the real
 * position. setPose turns the other way before handing the pose to the chip.
 *
 * The offsets in PinpointConfig keep the chip's meaning, so they go to the other pod:
 *   xPodOffset = how far FORWARD of the center the strafe pod is (forward +)
 *   yPodOffset = MINUS how far LEFT of the center the forward pod is (left +)
 *
 * Pedro's Pinpoint Tuner talks to the bare Pinpoint, so its directions and offsets don't apply here: check with the
 * Localization Test instead (see pedro.Constants).
 */
public class SwappedPodsPinpointLocalizer implements Localizer {
    private final PinpointLocalizer pinpoint;
    private MotionState state;

    public SwappedPodsPinpointLocalizer(HardwareMap hardwareMap, PinpointConfig config) {
        pinpoint = new PinpointLocalizer(hardwareMap, config);
        state = fromChip(pinpoint.state());
    }

    @Override
    public void update() {
        pinpoint.update();
        state = fromChip(pinpoint.state());
    }

    @Override
    public void setPose(Pose pose) {
        pinpoint.setPose(toChip(pose));
        state = state.withPose(pose);
    }

    @Override
    public MotionState state() {
        return state;
    }

    @Override
    public void reset() {
        pinpoint.reset();
    }

    /** The chip's pose turned 90° right: the real pose. Heading is the IMU's and needs nothing. */
    static Pose fromChip(Pose chip) {
        return new Pose(chip.y(), -chip.x(), chip.heading());
    }

    /** A real pose turned 90° left: what the chip has to hold for fromChip to give it back. */
    static Pose toChip(Pose pose) {
        return new Pose(-pose.y(), pose.x(), pose.heading());
    }

    /** The chip's field-frame velocity turned 90° right, the same as the position. */
    static Velocity fromChip(Velocity chip) {
        return new Velocity(chip.vy, -chip.vx, chip.omega);
    }

    private static MotionState fromChip(MotionState chip) {
        return MotionState.ofVelocity(fromChip(chip.pose()), fromChip(chip.velocity()));
    }
}
