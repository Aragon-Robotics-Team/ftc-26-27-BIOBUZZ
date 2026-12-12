package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;

import java.util.Locale;

/**
 * Works out the Pinpoint's pod config from three pushes, read with both pod directions FORWARD and no offsets: the
 * robot pushed straight forward, pushed straight left, and spun in place. No hardware, so it's unit tested; the
 * Odometry Setup OpMode does the pushing.
 *
 * <p>Forward push: the port that counts more is the forward pod, so if that's the Y port the cables are swapped
 * (PODS_SWAPPED, see SwappedPodsPinpointLocalizer). Its sign says which way it counts. Left push: the other port, and
 * its sign. Spin: a pod off the center rolls as the robot turns, by its offset times the turn, which gives the offsets.
 *
 * <p>The directions it picks: not swapped, the Pinpoint's own convention (X counts up moving forward, Y moving left);
 * swapped, the ones SwappedPodsPinpointLocalizer needs (X port, the strafe pod, counts up moving RIGHT; Y port, the
 * forward pod, counts up moving forward).
 */
public final class PodSetup {
    /** The forward push has to move the forward pod this many times more than the other one. */
    public static final double MIN_RATIO = 3;
    public static final double MIN_PUSH_INCHES = 6;
    public static final double MIN_SPIN_RADIANS = Math.PI;

    public final boolean swapped;
    public final EncoderDirection xDirection, yDirection;
    public final double xOffset, yOffset;         // inches, for PinpointConfig
    public final double forwardPodLeft;           // inches the forward pod is left of the center
    public final double strafePodAhead;           // inches the strafe pod is ahead of the center
    /** Why the pushes can't be trusted, or null if they look fine. */
    public final String problem;

    private PodSetup(boolean swapped, EncoderDirection xDirection, EncoderDirection yDirection, double xOffset,
                     double yOffset, double forwardPodLeft, double strafePodAhead, String problem) {
        this.swapped = swapped;
        this.xDirection = xDirection;
        this.yDirection = yDirection;
        this.xOffset = xOffset;
        this.yOffset = yOffset;
        this.forwardPodLeft = forwardPodLeft;
        this.strafePodAhead = strafePodAhead;
        this.problem = problem;
    }

    /**
     * @param forwardX X port ticks over the forward push (both directions FORWARD); likewise the rest
     * @param spinTurn how far the robot turned during the spin (radians, counter-clockwise positive)
     * @param ticksPerInch the pods' resolution
     */
    public static PodSetup solve(double forwardX, double forwardY, double leftX, double leftY,
                                 double spinX, double spinY, double spinTurn, double ticksPerInch) {
        boolean swapped = Math.abs(forwardY) > Math.abs(forwardX);
        double forwardPodPush = swapped ? forwardY : forwardX, forwardOther = swapped ? forwardX : forwardY;
        double strafePodPush = swapped ? leftX : leftY, strafeOther = swapped ? leftY : leftX;

        String problem = null;
        if (Math.abs(forwardPodPush) < MIN_PUSH_INCHES * ticksPerInch) {
            problem = String.format(Locale.US, "the forward push only moved %.1f in: push farther",
                    Math.abs(forwardPodPush) / ticksPerInch);
        } else if (Math.abs(forwardPodPush) < MIN_RATIO * Math.abs(forwardOther)) {
            problem = "the forward push moved both pods: push straight forward, not at an angle";
        } else if (Math.abs(strafePodPush) < MIN_PUSH_INCHES * ticksPerInch) {
            problem = String.format(Locale.US, "the left push only moved the strafe pod %.1f in: push farther, and"
                    + " straight sideways", Math.abs(strafePodPush) / ticksPerInch);
        } else if (Math.abs(strafePodPush) < MIN_RATIO * Math.abs(strafeOther)) {
            problem = "the left push moved the forward pod as much as the strafe pod: push straight left";
        } else if (Math.abs(spinTurn) < MIN_SPIN_RADIANS) {
            problem = String.format(Locale.US, "the spin only turned %.0f°: spin at least half a turn (two is better)",
                    Math.toDegrees(Math.abs(spinTurn)));
        }

        // +1 if the pod counts up moving forward (forward pod) / left (strafe pod), with direction FORWARD
        double forwardSign = Math.signum(forwardPodPush) >= 0 ? 1 : -1;
        double leftSign = Math.signum(strafePodPush) >= 0 ? 1 : -1;

        // The spin, in each pod's own sense (forward +, left +): a pod left of the center rolls backward as the robot
        // turns CCW, and a pod ahead of the center rolls left
        double turn = Math.abs(spinTurn) < 1e-6 ? 1e-6 : spinTurn;
        double forwardRoll = forwardSign * (swapped ? spinY : spinX) / ticksPerInch;
        double strafeRoll = leftSign * (swapped ? spinX : spinY) / ticksPerInch;
        double forwardPodLeft = -forwardRoll / turn;
        double strafePodAhead = strafeRoll / turn;

        if (!swapped) {
            return new PodSetup(false, direction(forwardSign > 0), direction(leftSign > 0),
                    forwardPodLeft, strafePodAhead, forwardPodLeft, strafePodAhead, problem);
        }
        // Swapped: Y port (forward pod) counts up moving forward, X port (strafe pod) counts up moving right
        return new PodSetup(true, direction(leftSign < 0), direction(forwardSign > 0),
                strafePodAhead, -forwardPodLeft, forwardPodLeft, strafePodAhead, problem);
    }

    private static EncoderDirection direction(boolean forward) {
        return forward ? EncoderDirection.FORWARD : EncoderDirection.REVERSED;
    }

    /** The lines to paste into pedro.Constants. */
    public String[] pasteLines() {
        return new String[] {
                "public static final boolean PODS_SWAPPED = " + swapped + ";",
                String.format(Locale.US, "c.xPodOffset.set(%.2f);", xOffset),
                String.format(Locale.US, "c.yPodOffset.set(%.2f);", yOffset),
                "c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection." + xDirection + ");",
                "c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection." + yDirection + ");",
        };
    }

    /** Where the pods are, in words. */
    public String describe() {
        return String.format(Locale.US, "Forward pod on the %s port, %.1f in %s of the center; strafe pod on the %s"
                        + " port, %.1f in %s the center. Cables %s.",
                swapped ? "Y" : "X", Math.abs(forwardPodLeft), forwardPodLeft >= 0 ? "left" : "right",
                swapped ? "X" : "Y", Math.abs(strafePodAhead), strafePodAhead >= 0 ? "ahead of" : "behind",
                swapped ? "SWAPPED (fixed in code)" : "the right way round");
    }
}
