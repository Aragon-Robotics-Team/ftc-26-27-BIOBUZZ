package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PodSetup;

/**
 * Sets up the Pinpoint's odometry pods without guessing: which port each pod is on (PODS_SWAPPED), which way each
 * counts, and where they are (the offsets). Reads the pods' raw counts while you:
 * 1. push the robot straight FORWARD (the way the intake faces) about 24 in, then press cross;
 * 2. push it straight LEFT about 24 in, then press cross;
 * 3. spin it in place counter-clockwise two turns or so, then press cross.
 * Triangle redoes the current step. Then it shows the five lines to paste into pedro.Constants (localizerConfig),
 * and runs the odometry with them so you can check before pasting: push forward and x goes up, push left and y goes
 * up, spin and the position stays put. Cross zeroes it again; square starts over.
 * Do it on the floor or field tiles with the pods touching, and hold the robot still whenever it's zeroing.
 */
@TeleOp(name = "Odometry Setup", group = "Tuning")
public class OdometrySetup extends LinearOpMode {
    private GoBildaPinpointDriver pinpoint;
    private TelemetryManager panels;
    private double ticksPerInch;

    @Override
    public void runOpMode() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        String name = Constants.localizerConfig.name.get();
        GoBildaOdometryPods podType = Constants.localizerConfig.podType.get();
        ticksPerInch = 25.4 * (podType == GoBildaOdometryPods.goBILDA_SWINGARM_POD ? 13.262911796569824
                : 19.894367218017578);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, name);

        while (opModeInInit()) {
            panels.addLine("Odometry Setup: push forward, push left, spin. Press start, then follow the steps.");
            panels.addLine("Keep the robot still when you press start (it zeroes the Pinpoint's gyro).");
            panels.update(telemetry);
            sleep(50);
        }

        while (opModeIsActive()) {
            rawMode();
            double[] forward = measure("1/3: push the robot straight FORWARD (the way the intake faces) about 24 in,"
                    + " then press cross.");
            if (forward == null) return;
            double[] left = measure("2/3: push the robot straight LEFT about 24 in, then press cross.");
            if (left == null) return;
            double[] spin = measure("3/3: spin the robot in place COUNTER-CLOCKWISE about two turns, then press cross.");
            if (spin == null) return;

            PodSetup setup = PodSetup.solve(forward[0], forward[1], left[0], left[1], spin[0], spin[1], spin[2],
                    ticksPerInch);
            if (setup.problem != null) {
                while (opModeIsActive() && !gamepad1.crossWasPressed()) {
                    panels.addLine("Can't use that: " + setup.problem + ".");
                    panels.addLine("Press cross to start over.");
                    panels.update(telemetry);
                    sleep(50);
                }
                continue;
            }
            if (!check(setup, name, podType)) return;
        }
    }

    /** Both directions FORWARD, no offsets: the counts the setup is worked out from. */
    private void rawMode() {
        pinpoint.setEncoderDirections(EncoderDirection.FORWARD, EncoderDirection.FORWARD);
        pinpoint.setOffsets(0, 0, DistanceUnit.INCH);
        pinpoint.resetPosAndIMU();
        sleep(500);
    }

    /**
     * Zero, then follow the counts until cross: {X port ticks, Y port ticks, turn (radians, CCW +)}. Triangle zeroes
     * again. Null if stopped.
     */
    private double[] measure(String prompt) {
        pinpoint.update();
        double x0 = pinpoint.getEncoderX(), y0 = pinpoint.getEncoderY();
        double lastHeading = pinpoint.getHeading(AngleUnit.RADIANS), turn = 0;
        while (opModeIsActive()) {
            pinpoint.update();
            double heading = pinpoint.getHeading(AngleUnit.RADIANS);
            turn += Math.atan2(Math.sin(heading - lastHeading), Math.cos(heading - lastHeading));
            lastHeading = heading;
            double dx = pinpoint.getEncoderX() - x0, dy = pinpoint.getEncoderY() - y0;
            if (gamepad1.crossWasPressed()) return new double[] {dx, dy, turn};
            if (gamepad1.triangleWasPressed()) {
                x0 = pinpoint.getEncoderX();
                y0 = pinpoint.getEncoderY();
                turn = 0;
            }
            panels.addLine(prompt);
            panels.addLine("Triangle: zero this step again.");
            panels.addData("X port", String.format("%+.0f ticks (%+.1f in)", dx, dx / ticksPerInch));
            panels.addData("Y port", String.format("%+.0f ticks (%+.1f in)", dy, dy / ticksPerInch));
            panels.addData("Turned (deg)", String.format("%+.0f", Math.toDegrees(turn)));
            panels.update(telemetry);
        }
        return null;
    }

    /** Run the odometry with the setup and show it, with the lines to paste. False if stopped, true to start over. */
    private boolean check(PodSetup setup, String name, GoBildaOdometryPods podType) {
        PinpointConfig config = new PinpointConfig(c -> {
            c.name.set(name);
            c.podType.set(podType);
            c.xPodOffset.set(setup.xOffset);
            c.yPodOffset.set(setup.yOffset);
            c.xPodDirection.set(setup.xDirection);
            c.yPodDirection.set(setup.yDirection);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);
        });
        Localizer localizer = Constants.localizer(hardwareMap, config, setup.swapped); // recalibrates the gyro: still
        localizer.setPose(Pose.zero());
        while (opModeIsActive()) {
            if (gamepad1.crossWasPressed()) localizer.setPose(Pose.zero());
            if (gamepad1.squareWasPressed()) return true;
            localizer.update();
            Pose pose = localizer.pose();
            panels.addLine(setup.describe());
            panels.addLine("Paste into pedro.Constants (PODS_SWAPPED, and in localizerConfig):");
            for (String line : setup.pasteLines()) panels.addLine("    " + line);
            panels.addLine("");
            panels.addLine("Check, from where you last pressed cross: push forward → x goes UP, push left → y goes UP,"
                    + " spin in place → x and y stay near 0.");
            panels.addData("x (in, forward)", String.format("%+.1f", pose.x()));
            panels.addData("y (in, left)", String.format("%+.1f", pose.y()));
            panels.addData("Heading (deg)", String.format("%+.0f", Math.toDegrees(pose.heading())));
            panels.addLine("Cross: zero again. Square: start the setup over.");
            panels.update(telemetry);
        }
        return false;
    }
}
