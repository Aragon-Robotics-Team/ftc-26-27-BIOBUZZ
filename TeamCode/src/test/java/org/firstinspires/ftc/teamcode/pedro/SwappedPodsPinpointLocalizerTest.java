package org.firstinspires.ftc.teamcode.pedro;

import static org.junit.Assert.assertEquals;

import com.pedropathing.math.Pose;

import org.junit.Test;

public class SwappedPodsPinpointLocalizerTest {
    private static final double TOLERANCE = 1e-6;
    // Where the pods are on the robot: forward pod 5.0 in left of the center, strafe pod 4.8 in behind it
    private static final double FORWARD_POD_LEFT = 5.0, STRAFE_POD_AHEAD = -4.8;
    // The config's offsets for the swapped ports (pedro.Constants.localizerConfig)
    private static final double X_OFFSET = STRAFE_POD_AHEAD, Y_OFFSET = -FORWARD_POD_LEFT;

    @Test
    public void toChipAndBackIsThePose() {
        Pose pose = new Pose(12, -30, 1.1);
        Pose back = SwappedPodsPinpointLocalizer.fromChip(SwappedPodsPinpointLocalizer.toChip(pose));
        assertEquals(pose.x(), back.x(), TOLERANCE);
        assertEquals(pose.y(), back.y(), TOLERANCE);
        assertEquals(pose.heading(), back.heading(), TOLERANCE);
    }

    /**
     * A Pinpoint with the strafe pod on its X port and the forward pod on Y, doing its usual odometry while the robot
     * drives, strafes and spins from a start pose that isn't the origin: turned back, it gives the real path.
     */
    @Test
    public void chipOdometryTurnedBackIsTheRealPath() {
        Pose start = new Pose(20, 40, 0.7);
        Pose chipStart = SwappedPodsPinpointLocalizer.toChip(start);
        double x = start.x(), y = start.y(), h = start.heading();
        double cx = chipStart.x(), cy = chipStart.y();

        for (int i = 0; i < 2000; i++) {
            double t = i * 0.01;
            // The robot's move this step, in its own frame
            double forward = 0.3 * Math.cos(t), strafe = 0.2 * Math.sin(1.7 * t), turn = 0.02 * Math.cos(0.5 * t);

            // What the pods roll (a turn rolls a pod by its offset from the center)
            double forwardPod = forward - FORWARD_POD_LEFT * turn;
            double strafePod = strafe + STRAFE_POD_AHEAD * turn;
            // Ports: X counts up moving right, Y counts up moving forward
            double portX = -strafePod, portY = forwardPod;
            // The chip, believing X is the forward pod and Y the strafe pod
            double chipForward = portX + X_OFFSET * turn, chipStrafe = portY - Y_OFFSET * turn;

            double mid = h + turn / 2, c = Math.cos(mid), s = Math.sin(mid);
            x += forward * c - strafe * s;
            y += forward * s + strafe * c;
            cx += chipForward * c - chipStrafe * s;
            cy += chipForward * s + chipStrafe * c;
            h += turn;
        }

        Pose real = SwappedPodsPinpointLocalizer.fromChip(new Pose(cx, cy, h));
        assertEquals(x, real.x(), TOLERANCE);
        assertEquals(y, real.y(), TOLERANCE);
    }
}
