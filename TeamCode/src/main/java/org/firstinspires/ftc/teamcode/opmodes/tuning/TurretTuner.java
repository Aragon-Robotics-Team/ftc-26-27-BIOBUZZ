package org.firstinspires.ftc.teamcode.opmodes.tuning;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.core.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

/**
 * Tune the turret PID with Panels: edit the values under Configurables > TurretTuner and watch
 * target / actual in the Graph. Copy the final values into RobotConstants.Launcher.
 * Start with the turret within 60° of forward. Before tuning, set up the encoder (the turret is unpowered in INIT):
 * a. Turn the turret CCW by hand: "Actual" must go up. If not, flip TURRET_ENCODER_REVERSED.
 * b. Face it straight forward and copy "Encoder raw (deg)" into TURRET_ENCODER_ZERO (editable live here).
 * c. Turn it a full encoder turn and check "Encoder volts min / max" reach about 0 and TURRET_ENCODER_MAX_VOLTAGE.
 * 0. Set kS (from the Turret Auto Tuner) so small errors still move the turret past friction.
 * 1. Raise kP until the turret gets to the target quickly, then back off if it overshoots.
 * 2. Add kD to damp any overshoot. Add kI only if it stalls just short of the target.
 * 3. kV (velocity feedforward for tracking): with maxPower 1, step 90°+ and read "Peak speed": kV ≈ 1 / that in rad/s.
 * Square / cross / circle (gamepad 1) jump the target left / center / right by stepDegrees, so you can watch the
 * response.
 */
@Configurable
@TeleOp(name = "Turret Tuner", group = "Tuning")
public class TurretTuner extends OpMode {
    public static double stepDegrees = 45;
    public static double kP = RobotConstants.Launcher.TURRET_KP;
    public static double kI = RobotConstants.Launcher.TURRET_KI;
    public static double kD = RobotConstants.Launcher.TURRET_KD;
    public static double kS = RobotConstants.Launcher.TURRET_KS;
    public static double maxPower = RobotConstants.Launcher.TURRET_MAX_POWER;
    public static double kV = RobotConstants.Launcher.TURRET_KV;
    // Encoder setup, live
    public static double encoderZeroDegrees = RobotConstants.Launcher.TURRET_ENCODER_ZERO;
    public static boolean encoderReversed = RobotConstants.Launcher.TURRET_ENCODER_REVERSED;

    private Launcher launcher;
    private TelemetryManager panels;
    private double minVolts = Double.POSITIVE_INFINITY, maxVolts = Double.NEGATIVE_INFINITY;
    private double lastAngle = Double.NaN, peakSpeed = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        Scheduler.reset();

        launcher = new Launcher(hardwareMap);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    @Override
    public void init_loop() {
        // Unpowered: turn the turret by hand to set up the encoder
        applyEncoderSettings();
        double actual = Math.toDegrees(launcher.readTurretAngle());
        showEncoder();
        panels.addLine("INIT: turret unpowered. Turn it CCW by hand: Actual must go up.");
        panels.addLine("Face it straight forward and copy Encoder raw into encoderZeroDegrees / TURRET_ENCODER_ZERO.");
        panels.addData("Actual (deg)", actual);
        panels.update(telemetry);
    }

    @Override
    public void start() {
        launcher.start();
        loopTimer.reset();
    }

    @Override
    public void loop() {
        // The launcher reads these every loop, so edits in Panels take effect right away
        RobotConstants.Launcher.TURRET_KP = kP;
        RobotConstants.Launcher.TURRET_KI = kI;
        RobotConstants.Launcher.TURRET_KD = kD;
        RobotConstants.Launcher.TURRET_KS = kS;
        RobotConstants.Launcher.TURRET_MAX_POWER = maxPower;
        RobotConstants.Launcher.TURRET_KV = kV;
        applyEncoderSettings();

        // Positive angle is counter-clockwise, i.e. to the left
        // (WasPressed() only reports a press once, so read each one once)
        boolean left = gamepad1.squareWasPressed(), center = gamepad1.crossWasPressed(), right = gamepad1.circleWasPressed();
        if (left) schedule(launcher.turnTurretTo(Math.toRadians(stepDegrees)));
        if (center) schedule(launcher.turnTurretTo(0));
        if (right) schedule(launcher.turnTurretTo(Math.toRadians(-stepDegrees)));
        if (left || center || right) peakSpeed = 0;

        launcher.update();
        Scheduler.execute();

        double target = Math.toDegrees(launcher.getTurretTargetAngle());
        double actual = Math.toDegrees(launcher.getTurretAngle());
        // Peak speed of the last step: with the power maxed out, it's about the free speed, so kV ≈ 1 / that (rad/s)
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (!Double.isNaN(lastAngle) && dt > 0) peakSpeed = Math.max(peakSpeed, Math.abs(actual - lastAngle) / dt);
        lastAngle = actual;
        panels.addLine("Square left, cross center, circle right");
        panels.addData("On target", launcher.isTurretOnTarget());
        panels.addData("Target (deg)", target);
        panels.addData("Actual (deg)", actual);
        panels.addData("Error (deg)", target - actual);
        panels.addData("Power", launcher.getTurretPower());
        panels.addData("Peak speed this step (deg/s)", peakSpeed);
        showEncoder();
        panels.update(telemetry);
    }

    private void applyEncoderSettings() {
        RobotConstants.Launcher.TURRET_ENCODER_ZERO = encoderZeroDegrees;
        RobotConstants.Launcher.TURRET_ENCODER_REVERSED = encoderReversed;
    }

    private void showEncoder() {
        double volts = launcher.getEncoderVolts();
        minVolts = Math.min(minVolts, volts);
        maxVolts = Math.max(maxVolts, volts);
        panels.addData("Encoder raw (deg)", launcher.getEncoderDegrees());
        panels.addData("Encoder volts min / max", String.format("%.3f / %.3f", minVolts, maxVolts));
    }

    @Override
    public void stop() {
        Scheduler.reset();
        launcher.stop();
    }
}
