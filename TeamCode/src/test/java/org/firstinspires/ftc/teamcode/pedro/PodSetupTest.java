package org.firstinspires.ftc.teamcode.pedro;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;

import org.junit.Test;

public class PodSetupTest {
    private static final double TPI = 19.894367218017578 * 25.4; // 4-bar pod ticks per inch
    private static final double L = 5.0, D = -4.8; // forward pod left of center, strafe pod ahead of center

    /** A robot's wiring: which port each pod is on, and which way each counts with direction FORWARD. */
    private static final class Robot {
        final boolean swapped;
        final double forwardSign, strafeSign;

        Robot(boolean swapped, double forwardSign, double strafeSign) {
            this.swapped = swapped;
            this.forwardSign = forwardSign;
            this.strafeSign = strafeSign;
        }

        /** {X port, Y port} raw ticks for a move in the robot's frame (inches, radians). */
        double[] ports(double forward, double left, double turn) {
            double forwardPod = forwardSign * (forward - L * turn) * TPI;
            double strafePod = strafeSign * (left + D * turn) * TPI;
            return swapped ? new double[] {strafePod, forwardPod} : new double[] {forwardPod, strafePod};
        }
    }

    private static double sign(EncoderDirection d) {
        return d == EncoderDirection.FORWARD ? 1 : -1;
    }

    @Test
    public void everyWiringEndsUpWithTheRealPath() {
        for (boolean swapped : new boolean[] {false, true}) {
            for (double fs : new double[] {1, -1}) {
                for (double ss : new double[] {1, -1}) {
                    Robot robot = new Robot(swapped, fs, ss);
                    String name = "swapped " + swapped + ", forward " + fs + ", strafe " + ss;
                    double[] f = robot.ports(24, 0.3, 0); // pushes are never quite straight
                    double[] l = robot.ports(-0.4, 20, 0);
                    double[] s = robot.ports(0.2, -0.1, 4 * Math.PI);
                    PodSetup setup = PodSetup.solve(f[0], f[1], l[0], l[1], s[0], s[1], 4 * Math.PI, TPI);
                    assertNull(name, setup.problem);
                    assertEquals(name, swapped, setup.swapped);
                    assertEquals(name, L, setup.forwardPodLeft, 0.1);
                    assertEquals(name, D, setup.strafePodAhead, 0.1);
                    checkPath(robot, setup, name);
                }
            }
        }
    }

    /** The Pinpoint with this setup (plus the swap fix when swapped) on a drive with turns gives the real pose. */
    private static void checkPath(Robot robot, PodSetup setup, String name) {
        double x = 0, y = 0, h = 0, cx = 0, cy = 0;
        for (int i = 0; i < 2000; i++) {
            double t = i * 0.01;
            double forward = 0.3 * Math.cos(t), left = 0.2 * Math.sin(1.7 * t), turn = 0.02 * Math.cos(0.5 * t);
            double[] p = robot.ports(forward, left, turn);
            double encX = sign(setup.xDirection) * p[0] / TPI, encY = sign(setup.yDirection) * p[1] / TPI;
            double chipForward = encX + setup.xOffset * turn, chipLeft = encY - setup.yOffset * turn;
            double c = Math.cos(h + turn / 2), sn = Math.sin(h + turn / 2);
            x += forward * c - left * sn;
            y += forward * sn + left * c;
            cx += chipForward * c - chipLeft * sn;
            cy += chipForward * sn + chipLeft * c;
            h += turn;
        }
        Pose chip = new Pose(cx, cy, h);
        Pose out = setup.swapped ? SwappedPodsPinpointLocalizer.fromChip(chip) : chip;
        assertEquals(name, x, out.x(), 0.05); // the off-center spin puts the offsets a hair off
        assertEquals(name, y, out.y(), 0.05);
    }

    @Test
    public void flagsBadPushes() {
        Robot robot = new Robot(true, 1, -1);
        double[] f = robot.ports(24, 0, 0), l = robot.ports(0, 20, 0), s = robot.ports(0, 0, 4 * Math.PI);
        double[] diagonal = robot.ports(20, 15, 0);
        assertNotNull(PodSetup.solve(diagonal[0], diagonal[1], l[0], l[1], s[0], s[1], 4 * Math.PI, TPI).problem);
        assertNotNull(PodSetup.solve(f[0], f[1], f[0], f[1], s[0], s[1], 4 * Math.PI, TPI).problem);
        assertNotNull(PodSetup.solve(f[0], f[1], l[0], l[1], s[0], s[1], 0.5, TPI).problem);
        assertNotNull(PodSetup.solve(1, 2, l[0], l[1], s[0], s[1], 4 * Math.PI, TPI).problem);
    }
}
