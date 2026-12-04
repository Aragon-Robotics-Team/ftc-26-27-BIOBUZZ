package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.core.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Matchloader;

/**
 * Set the matchloader's up / down positions and the trim between its two servos. Only the matchloader moves.
 * <p>
 * 1. Trim first: with the bar halfway, gamepad 1 dpad left / right moves only the right servo (RIGHT_TRIM) by 0.005.
 *    Set it so neither servo buzzes and the bar isn't twisted (both plates at the same angle).
 * 2. Dpad up / down move both by 0.01, bumpers by 0.002. Find the stowed position (bar up, clear of the intake) and
 *    the matchloading one (bar down in front of the intake, on the linkage stoppers but not pushing into them).
 * 3. Square saves the current position as UP, circle as DOWN (live); triangle / cross go to UP / DOWN to check.
 *    Copy UP_POSITION, DOWN_POSITION and RIGHT_TRIM into RobotConstants.Matchloader.
 */
@Configurable
@TeleOp(name = "Matchloader Tuner", group = "Tuning")
public class MatchloaderTuner extends OpMode {
    public static double rightTrim = RobotConstants.Matchloader.RIGHT_TRIM;

    private Matchloader matchloader;
    private TelemetryManager panels;
    private double position;

    @Override
    public void init() {
        matchloader = new Matchloader(hardwareMap);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        position = RobotConstants.Matchloader.UP_POSITION;
    }

    @Override
    public void loop() {
        if (gamepad1.dpadRightWasPressed()) rightTrim += 0.005;
        if (gamepad1.dpadLeftWasPressed()) rightTrim -= 0.005;
        RobotConstants.Matchloader.RIGHT_TRIM = rightTrim;

        if (gamepad1.dpadUpWasPressed()) position += 0.01;
        if (gamepad1.dpadDownWasPressed()) position -= 0.01;
        if (gamepad1.rightBumperWasPressed()) position += 0.002;
        if (gamepad1.leftBumperWasPressed()) position -= 0.002;
        if (gamepad1.squareWasPressed()) RobotConstants.Matchloader.UP_POSITION = position;
        if (gamepad1.circleWasPressed()) RobotConstants.Matchloader.DOWN_POSITION = position;
        if (gamepad1.triangleWasPressed()) position = RobotConstants.Matchloader.UP_POSITION;
        if (gamepad1.crossWasPressed()) position = RobotConstants.Matchloader.DOWN_POSITION;
        position = Range.clip(position, 0, 1);
        matchloader.setPosition(position);

        panels.addLine("Dpad ↑↓ ±0.01, bumpers ±0.002, dpad ←→ right trim ±0.005");
        panels.addLine("Square save UP, circle save DOWN, triangle go UP, cross go DOWN");
        panels.addData("Position", String.format("%.3f", position));
        panels.addData("RIGHT_TRIM", String.format("%.3f", rightTrim));
        panels.addData("UP_POSITION", String.format("%.3f", RobotConstants.Matchloader.UP_POSITION));
        panels.addData("DOWN_POSITION", String.format("%.3f", RobotConstants.Matchloader.DOWN_POSITION));
        panels.update(telemetry);
    }
}
