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
 * Set each matchloader servo's own up and down position (four numbers). Only the matchloader moves.
 * <p>
 * Dpad left / right picks which servo the nudges move: BOTH, LEFT or RIGHT. Dpad up / down nudge by 0.01, bumpers
 * by 0.002.
 * 1. With BOTH selected, find roughly the up (bar stowed, clear of the intake) and down (bar on the linkage
 *    stoppers, not pushing into them) positions.
 * 2. For each end, select LEFT then RIGHT and nudge each until its plate sits where it should and the servo isn't
 *    buzzing or straining. Always arrive from the same direction (e.g. from below) so backlash doesn't mislead.
 * 3. Square saves the selected servo(s) as UP, circle as DOWN (live, so triangle / cross can check them).
 *    Triangle / cross drive both servos to their saved UP / DOWN positions.
 * 4. Copy the four numbers shown into RobotConstants.Matchloader.
 */
@Configurable
@TeleOp(name = "Matchloader Tuner", group = "Tuning")
public class MatchloaderTuner extends OpMode {
    private static final String[] SELECTIONS = {"BOTH", "LEFT", "RIGHT"};

    private Matchloader matchloader;
    private TelemetryManager panels;
    private double leftPos, rightPos;
    private int selected = 0;

    @Override
    public void init() {
        matchloader = new Matchloader(hardwareMap);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        leftPos = RobotConstants.Matchloader.LEFT_UP_POSITION;
        rightPos = RobotConstants.Matchloader.RIGHT_UP_POSITION;
    }

    @Override
    public void loop() {
        if (gamepad1.dpadRightWasPressed()) selected = (selected + 1) % SELECTIONS.length;
        if (gamepad1.dpadLeftWasPressed()) selected = (selected + SELECTIONS.length - 1) % SELECTIONS.length;

        double step = 0;
        if (gamepad1.dpadUpWasPressed()) step += 0.01;
        if (gamepad1.dpadDownWasPressed()) step -= 0.01;
        if (gamepad1.rightBumperWasPressed()) step += 0.002;
        if (gamepad1.leftBumperWasPressed()) step -= 0.002;
        if (selected != 2) leftPos += step;
        if (selected != 1) rightPos += step;

        boolean saveLeft = selected != 2, saveRight = selected != 1;
        if (gamepad1.squareWasPressed()) {
            if (saveLeft) RobotConstants.Matchloader.LEFT_UP_POSITION = leftPos;
            if (saveRight) RobotConstants.Matchloader.RIGHT_UP_POSITION = rightPos;
        }
        if (gamepad1.circleWasPressed()) {
            if (saveLeft) RobotConstants.Matchloader.LEFT_DOWN_POSITION = leftPos;
            if (saveRight) RobotConstants.Matchloader.RIGHT_DOWN_POSITION = rightPos;
        }
        if (gamepad1.triangleWasPressed()) {
            leftPos = RobotConstants.Matchloader.LEFT_UP_POSITION;
            rightPos = RobotConstants.Matchloader.RIGHT_UP_POSITION;
        }
        if (gamepad1.crossWasPressed()) {
            leftPos = RobotConstants.Matchloader.LEFT_DOWN_POSITION;
            rightPos = RobotConstants.Matchloader.RIGHT_DOWN_POSITION;
        }
        leftPos = Range.clip(leftPos, 0, 1);
        rightPos = Range.clip(rightPos, 0, 1);
        matchloader.setPositions(leftPos, rightPos);

        panels.addLine("Dpad <> select servo, dpad ^v nudge 0.01, bumpers 0.002");
        panels.addLine("Square save UP, circle save DOWN (selected servo), triangle go UP, cross go DOWN");
        panels.addData("Selected", SELECTIONS[selected]);
        panels.addData("Left / right now", String.format("%.3f / %.3f", leftPos, rightPos));
        panels.addData("LEFT_UP_POSITION", String.format("%.3f", RobotConstants.Matchloader.LEFT_UP_POSITION));
        panels.addData("RIGHT_UP_POSITION", String.format("%.3f", RobotConstants.Matchloader.RIGHT_UP_POSITION));
        panels.addData("LEFT_DOWN_POSITION", String.format("%.3f", RobotConstants.Matchloader.LEFT_DOWN_POSITION));
        panels.addData("RIGHT_DOWN_POSITION", String.format("%.3f", RobotConstants.Matchloader.RIGHT_DOWN_POSITION));
        panels.update(telemetry);
    }
}
