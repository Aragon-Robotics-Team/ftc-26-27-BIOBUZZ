package org.firstinspires.ftc.teamcode.opmodes.tuning;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.core.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.TurretServoMap;

/**
 * Shows the position sent to each turret servo (left and right) as the turret moves, next to the angle each one maps to
 * and where the encoder says the turret is. The Axons don't report where they are: these are the positions the code
 * sent, the same ones a match sends (it goes through the Launcher, so the soft limits and right trim apply).
 * POSITION mode only.
 * <p>
 * Gamepad 1: dpad left / right turn the turret left / right by stepDegrees, bumpers by 1°, cross goes to 0°.
 * The turret is unpowered in INIT.
 */
@Configurable
@TeleOp(name = "Turret Servo Monitor", group = "Tuning")
public class TurretServoMonitor extends OpMode {
    public static double stepDegrees = 10;

    private Launcher launcher;
    private TelemetryManager panels;
    private double targetDegrees = 0;

    @Override
    public void init() {
        Scheduler.reset();
        launcher = new Launcher(hardwareMap);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    @Override
    public void init_loop() {
        if (!launcher.isTurretPositionMode()) {
            panels.addLine("TURRET_MODE is " + RobotConstants.Launcher.TURRET_MODE
                    + ": servo positions only exist in POSITION mode.");
        }
        panels.addLine("INIT: turret unpowered, nothing sent yet. Press start: it goes to 0°.");
        panels.addData("Encoder angle (deg)", fmt(Math.toDegrees(launcher.readTurretAngle())));
        panels.update(telemetry);
    }

    @Override
    public void start() {
        launcher.start();
        schedule(launcher.turnTurretTo(0));
    }

    @Override
    public void loop() {
        boolean moved = false;
        if (gamepad1.dpadLeftWasPressed()) { targetDegrees += stepDegrees; moved = true; }
        if (gamepad1.dpadRightWasPressed()) { targetDegrees -= stepDegrees; moved = true; }
        if (gamepad1.leftBumperWasPressed()) { targetDegrees += 1; moved = true; }
        if (gamepad1.rightBumperWasPressed()) { targetDegrees -= 1; moved = true; }
        if (gamepad1.crossWasPressed()) { targetDegrees = 0; moved = true; }
        // The Launcher's limits: the angle soft limits, narrowed to TURRET_SERVO_MIN / MAX_POSITION
        targetDegrees = Range.clip(targetDegrees, Math.toDegrees(launcher.getTurretMinAngle()),
                Math.toDegrees(launcher.getTurretMaxAngle()));
        if (moved) schedule(launcher.turnTurretTo(Math.toRadians(targetDegrees)));

        launcher.update();
        Scheduler.execute();

        double zero = RobotConstants.Launcher.TURRET_SERVO_ZERO_POSITION;
        double degPerUnit = RobotConstants.Launcher.TURRET_SERVO_DEG_PER_UNIT;
        double left = launcher.getTurretServoPosition();
        double right = launcher.getTurretRightServoPosition();

        panels.addLine("Dpad left/right ±" + stepDegrees + "°, bumpers ±1°, cross 0°");
        panels.addData("Target (deg)", fmt(targetDegrees));
        panels.addData("Left servo position", fmt3(left));
        panels.addData("Right servo position", RobotConstants.Launcher.TURRET_RIGHT_SERVO_ENABLED
                ? fmt3(right) : "off (TURRET_RIGHT_SERVO_ENABLED false)");
        panels.addData("Right - left", fmt3(right - left));
        panels.addData("Left maps to (deg)", fmt(Math.toDegrees(TurretServoMap.angle(left, zero, degPerUnit))));
        panels.addData("Right maps to (deg)", fmt(Math.toDegrees(TurretServoMap.angle(right, zero, degPerUnit))));
        panels.addData("Encoder angle (deg)", fmt(Math.toDegrees(launcher.getTurretAngle())));
        panels.addData("Limits (deg)", String.format("%.1f .. %.1f   (servo %.3f .. %.3f)",
                Math.toDegrees(launcher.getTurretMinAngle()), Math.toDegrees(launcher.getTurretMaxAngle()),
                RobotConstants.Launcher.TURRET_SERVO_MIN_POSITION, RobotConstants.Launcher.TURRET_SERVO_MAX_POSITION));
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        launcher.stop();
    }

    private static String fmt(double v) {
        return Double.isNaN(v) ? "-" : String.format("%.1f", v);
    }

    private static String fmt3(double v) {
        return Double.isNaN(v) ? "-" : String.format("%.4f", v);
    }
}
