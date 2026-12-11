package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.core.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

/**
 * Set the hood's servo range: the lowest and highest servo positions the code may use. MIN is taken to be the hood's
 * low stop (HOOD_MIN_ANGLE, 55° above horizontal) and MAX its high stop (HOOD_MAX_ANGLE, 75° above horizontal); angles
 * in between are spread evenly between the two positions. Nothing here measures an angle. Only the hood servo moves.
 * <p>
 * Gamepad 1 dpad up / down moves the servo by 0.01, bumpers by 0.002. Move to just above the low hard stop (the servo
 * shouldn't buzz) and press square to save it as MIN. Move to just below the high stop and press circle to save it as
 * MAX. Triangle / cross go to MAX / MIN to check. Copy HOOD_MIN_POSITION and HOOD_MAX_POSITION into
 * RobotConstants.Launcher.
 */
@TeleOp(name = "Hood Tuner", group = "Tuning")
public class HoodTuner extends OpMode {
    private Servo hood;
    private TelemetryManager panels;
    private double position;

    @Override
    public void init() {
        hood = hardwareMap.get(Servo.class, RobotConstants.Launcher.HOOD_SERVO_NAME);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        position = RobotConstants.Launcher.HOOD_MIN_POSITION;
    }

    @Override
    public void init_loop() {
        panels.addLine("Press start: the hood goes to HOOD_MIN_POSITION, then dpad / bumpers move it.");
        panels.update(telemetry);
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) position += 0.01;
        if (gamepad1.dpadDownWasPressed()) position -= 0.01;
        if (gamepad1.rightBumperWasPressed()) position += 0.002;
        if (gamepad1.leftBumperWasPressed()) position -= 0.002;
        position = Range.clip(position, 0, 1);
        if (gamepad1.squareWasPressed()) RobotConstants.Launcher.HOOD_MIN_POSITION = position;
        if (gamepad1.circleWasPressed()) RobotConstants.Launcher.HOOD_MAX_POSITION = position;
        if (gamepad1.triangleWasPressed()) position = RobotConstants.Launcher.HOOD_MAX_POSITION;
        if (gamepad1.crossWasPressed()) position = RobotConstants.Launcher.HOOD_MIN_POSITION;
        hood.setPosition(position);

        panels.addLine("Dpad ±0.01, bumpers ±0.002");
        panels.addLine("Square save MIN, circle save MAX, cross go MIN, triangle go MAX");
        panels.addData("Servo position", String.format("%.3f", position));
        panels.addData("Launch angle, from the design (deg)", String.format("%.1f", Math.toDegrees(Launcher.hoodAngleAt(position))));
        panels.addData("HOOD_MIN_POSITION", String.format("%.3f  (%.1f deg)",
                RobotConstants.Launcher.HOOD_MIN_POSITION, Math.toDegrees(RobotConstants.Launcher.HOOD_MIN_ANGLE)));
        panels.addData("HOOD_MAX_POSITION", String.format("%.3f  (%.1f deg)",
                RobotConstants.Launcher.HOOD_MAX_POSITION, Math.toDegrees(RobotConstants.Launcher.HOOD_MAX_ANGLE)));
        panels.update(telemetry);
    }
}
