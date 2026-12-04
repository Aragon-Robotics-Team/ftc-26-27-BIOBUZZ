package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.core.RobotConstants;
import org.firstinspires.ftc.teamcode.core.ShotSolver;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

/**
 * Calibrate the hood: which servo positions give which launch angles, and how far it can go. Only the hood servo
 * moves. Do this before running TeleOp with a new hood or after re-seating its gears: a wrong calibration can drive
 * the hood into its stops.
 * <p>
 * 1. Gamepad 1 dpad up / down moves the servo by 0.01, bumpers by 0.002. Find each end of the hood's travel and back
 *    off a little from the stop (the servo shouldn't buzz).
 * 2. At a low and a high position, measure the launch angle: the hood lip's direction of travel for the ball, e.g. a
 *    phone level on a straightedge laid along the hood just past the last counter-roller (it's the tangent to the
 *    flywheel there). Put the two pairs into lowAngleDegrees / lowPosition and highAngleDegrees / highPosition here
 *    (live), and into HOOD_LOW_ANGLE / POSITION and HOOD_HIGH_ANGLE / POSITION in RobotConstants.Launcher.
 * 3. Set HOOD_MIN_ANGLE / HOOD_MAX_ANGLE a degree or two inside the ends you found.
 * 4. Check: triangle / cross / square send the hood to max / min / the middle through the calibration. Measure that
 *    they're right.
 */
@Configurable
@TeleOp(name = "Hood Tuner", group = "Tuning")
public class HoodTuner extends OpMode {
    public static double lowAngleDegrees = Math.toDegrees(RobotConstants.Launcher.HOOD_LOW_ANGLE);
    public static double lowPosition = RobotConstants.Launcher.HOOD_LOW_POSITION;
    public static double highAngleDegrees = Math.toDegrees(RobotConstants.Launcher.HOOD_HIGH_ANGLE);
    public static double highPosition = RobotConstants.Launcher.HOOD_HIGH_POSITION;

    private Servo hood;
    private TelemetryManager panels;
    private double position;

    @Override
    public void init() {
        hood = hardwareMap.get(Servo.class, RobotConstants.Launcher.HOOD_SERVO_NAME);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        position = Launcher.hoodPosition(ShotSolver.clampHood(
                (RobotConstants.Launcher.HOOD_MIN_ANGLE + RobotConstants.Launcher.HOOD_MAX_ANGLE) / 2));
    }

    @Override
    public void init_loop() {
        panels.addLine("Press start: the hood goes to the middle of its range, then dpad / bumpers move it.");
        panels.update(telemetry);
    }

    @Override
    public void loop() {
        RobotConstants.Launcher.HOOD_LOW_ANGLE = Math.toRadians(lowAngleDegrees);
        RobotConstants.Launcher.HOOD_LOW_POSITION = lowPosition;
        RobotConstants.Launcher.HOOD_HIGH_ANGLE = Math.toRadians(highAngleDegrees);
        RobotConstants.Launcher.HOOD_HIGH_POSITION = highPosition;

        if (gamepad1.dpadUpWasPressed()) position += 0.01;
        if (gamepad1.dpadDownWasPressed()) position -= 0.01;
        if (gamepad1.rightBumperWasPressed()) position += 0.002;
        if (gamepad1.leftBumperWasPressed()) position -= 0.002;
        if (gamepad1.triangleWasPressed()) position = Launcher.hoodPosition(RobotConstants.Launcher.HOOD_MAX_ANGLE);
        if (gamepad1.crossWasPressed()) position = Launcher.hoodPosition(RobotConstants.Launcher.HOOD_MIN_ANGLE);
        if (gamepad1.squareWasPressed()) position = Launcher.hoodPosition(
                (RobotConstants.Launcher.HOOD_MIN_ANGLE + RobotConstants.Launcher.HOOD_MAX_ANGLE) / 2);
        position = Range.clip(position, 0, 1);
        hood.setPosition(position);

        panels.addLine("Dpad ±0.01, bumpers ±0.002, triangle max / cross min / square middle");
        panels.addData("Servo position", String.format("%.3f", position));
        panels.addData("Launch angle by the calibration (deg)",
                String.format("%.1f", Math.toDegrees(Launcher.hoodAngleAt(position))));
        panels.addData("Range used (deg)", String.format("%.0f to %.0f",
                Math.toDegrees(RobotConstants.Launcher.HOOD_MIN_ANGLE),
                Math.toDegrees(RobotConstants.Launcher.HOOD_MAX_ANGLE)));
        panels.update(telemetry);
    }
}
