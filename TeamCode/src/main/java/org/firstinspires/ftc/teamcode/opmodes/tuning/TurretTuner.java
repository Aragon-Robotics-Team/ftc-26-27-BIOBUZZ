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
import org.firstinspires.ftc.teamcode.subsystems.TurretServoMap;

/**
 * Set up and check the turret with Panels: edit the values under Configurables > TurretTuner and watch target / actual
 * in the Graph. Copy the final values into RobotConstants.Launcher.
 * Start with the turret within 60° of forward. Before anything else, set up the encoder (the turret is unpowered in
 * INIT):
 * a. Turn the turret CCW by hand: "Actual" must go up. If not, flip TURRET_ENCODER_REVERSED.
 * b. Face it straight forward and copy "Encoder raw (deg)" into TURRET_ENCODER_ZERO (editable live here).
 * c. Turn it a full encoder turn and check "Encoder volts min / max" reach about 0 and TURRET_ENCODER_MAX_VOLTAGE.
 * <p>
 * TURRET_MODE = POSITION (Axons in servo mode):
 * 1. Press triangle: the turret goes to -calDegrees, then +calDegrees, reads the encoder at each, and works out
 *    servoZeroPosition and servoDegPerUnit (applied right away; paste the printed lines into RobotConstants).
 *    Press triangle again to check: "Holding error" should then stay within about 1° at every step.
 * 2. Step around with square / cross / circle. Hold still and feel both servos: if they buzz or warm up, they're
 *    fighting; nudge rightTrim until they stop (or set rightEnabled false to run on the left servo alone).
 * <p>
 * TURRET_MODE = CR_PID (Axons in CR mode):
 * 0. Set kS (from the Turret Auto Tuner) so small errors still move the turret past friction.
 * 1. Raise kP until the turret gets to the target quickly, then back off if it overshoots.
 * 2. Add kD to damp any overshoot. Add kI only if it stalls just short of the target.
 * 3. kV (velocity feedforward for tracking): with maxPower 1, step 90°+ and read "Peak speed": kV ≈ 1 / that in rad/s.
 * <p>
 * Square / cross / circle (gamepad 1) jump the target left / center / right by stepDegrees, so you can watch the
 * response.
 */
@Configurable
@TeleOp(name = "Turret Tuner", group = "Tuning")
public class TurretTuner extends OpMode {
    public static double stepDegrees = 45;
    // CR_PID mode
    public static double kP = RobotConstants.Launcher.TURRET_KP;
    public static double kI = RobotConstants.Launcher.TURRET_KI;
    public static double kD = RobotConstants.Launcher.TURRET_KD;
    public static double kS = RobotConstants.Launcher.TURRET_KS;
    public static double maxPower = RobotConstants.Launcher.TURRET_MAX_POWER;
    public static double kV = RobotConstants.Launcher.TURRET_KV;
    // POSITION mode
    public static double servoZeroPosition = RobotConstants.Launcher.TURRET_SERVO_ZERO_POSITION;
    public static double servoDegPerUnit = RobotConstants.Launcher.TURRET_SERVO_DEG_PER_UNIT;
    public static double rightTrim = RobotConstants.Launcher.TURRET_RIGHT_SERVO_TRIM;
    public static boolean rightEnabled = RobotConstants.Launcher.TURRET_RIGHT_SERVO_ENABLED;
    public static double calDegrees = 40;     // calibration goes to ±this (well inside the soft limits)
    public static double calSettleS = 1.5;    // wait this long at each calibration point before reading the encoder
    // Encoder setup, live
    public static double encoderZeroDegrees = RobotConstants.Launcher.TURRET_ENCODER_ZERO;
    public static boolean encoderReversed = RobotConstants.Launcher.TURRET_ENCODER_REVERSED;

    private Launcher launcher;
    private TelemetryManager panels;
    private double minVolts = Double.POSITIVE_INFINITY, maxVolts = Double.NEGATIVE_INFINITY;
    private double lastAngle = Double.NaN, peakSpeed = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    // Calibration (POSITION mode): 0 idle, 1 going to -calDegrees, 2 going to +calDegrees
    private int calPhase = 0;
    private final ElapsedTime calTimer = new ElapsedTime();
    private double calPosition1, calAngle1;
    private String calResult = "not run yet (triangle)";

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
        panels.addLine("Turret mode: " + RobotConstants.Launcher.TURRET_MODE);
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
        RobotConstants.Launcher.TURRET_SERVO_ZERO_POSITION = servoZeroPosition;
        RobotConstants.Launcher.TURRET_SERVO_DEG_PER_UNIT = servoDegPerUnit;
        RobotConstants.Launcher.TURRET_RIGHT_SERVO_TRIM = rightTrim;
        RobotConstants.Launcher.TURRET_RIGHT_SERVO_ENABLED = rightEnabled;
        applyEncoderSettings();

        // Positive angle is counter-clockwise, i.e. to the left
        // (WasPressed() only reports a press once, so read each one once)
        boolean left = gamepad1.squareWasPressed(), center = gamepad1.crossWasPressed(), right = gamepad1.circleWasPressed();
        boolean calibrate = gamepad1.triangleWasPressed();
        if (left || center || right) calPhase = 0; // a step cancels a calibration
        if (left) schedule(launcher.turnTurretTo(Math.toRadians(stepDegrees)));
        if (center) schedule(launcher.turnTurretTo(0));
        if (right) schedule(launcher.turnTurretTo(Math.toRadians(-stepDegrees)));
        if (left || center || right) peakSpeed = 0;
        if (calibrate && launcher.isTurretPositionMode()) startCalibration();

        launcher.update();
        Scheduler.execute();
        if (calPhase != 0) stepCalibration();
        launcher.setTurretRewrapEnabled(calPhase == 0);

        double target = Math.toDegrees(launcher.getTurretTargetAngle());
        double actual = Math.toDegrees(launcher.getTurretAngle());
        // Peak speed of the last step: with the power maxed out, it's about the free speed, so kV ≈ 1 / that (rad/s)
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (!Double.isNaN(lastAngle) && dt > 0) peakSpeed = Math.max(peakSpeed, Math.abs(actual - lastAngle) / dt);
        lastAngle = actual;
        panels.addLine("Mode " + RobotConstants.Launcher.TURRET_MODE + ": square left, cross center, circle right"
                + (launcher.isTurretPositionMode() ? ", triangle calibrate" : ""));
        panels.addData("On target", launcher.isTurretOnTarget());
        panels.addData("Target (deg)", target);
        panels.addData("Actual (deg)", actual);
        panels.addData(launcher.isTurretPositionMode() ? "Holding error (deg)" : "Error (deg)", target - actual);
        if (launcher.isTurretPositionMode()) {
            panels.addData("Servo position", launcher.getTurretServoPosition());
            panels.addData("Calibration", calResult);
            panels.addData("Encoder rewraps", launcher.getTurretRewraps());
        } else {
            panels.addData("Power", launcher.getTurretPower());
        }
        panels.addData("Peak speed this step (deg/s)", peakSpeed);
        showEncoder();
        panels.update(telemetry);
    }

    private void startCalibration() {
        calPhase = 1;
        calTimer.reset();
        calResult = "running: going to -" + calDegrees + "°";
        schedule(launcher.turnTurretTo(Math.toRadians(-calDegrees)));
    }

    /** Wait at each point, read where the encoder says the turret got to, and fit the servo's line through the two. */
    private void stepCalibration() {
        if (calTimer.seconds() < calSettleS) return;
        if (calPhase == 1) {
            calPosition1 = launcher.getTurretServoPosition();
            calAngle1 = launcher.getTurretAngle();
            calPhase = 2;
            calTimer.reset();
            calResult = "running: going to +" + calDegrees + "°";
            schedule(launcher.turnTurretTo(Math.toRadians(calDegrees)));
            return;
        }
        double position2 = launcher.getTurretServoPosition(), angle2 = launcher.getTurretAngle();
        calPhase = 0;
        TurretServoMap.Calibration c = TurretServoMap.calibrate(calPosition1, calAngle1, position2, angle2);
        if (c == null) {
            calResult = String.format("FAILED: the turret didn't move (%.1f° at %.3f, %.1f° at %.3f). Servos powered?"
                    + " Programmed in servo mode?", Math.toDegrees(calAngle1), calPosition1, Math.toDegrees(angle2), position2);
        } else {
            servoZeroPosition = c.zero;
            servoDegPerUnit = c.degPerUnit;
            calResult = String.format("TURRET_SERVO_ZERO_POSITION = %.4f; TURRET_SERVO_DEG_PER_UNIT = %.1f;"
                    + " (%.1f° at %.3f, %.1f° at %.3f). Press triangle again to check.", c.zero, c.degPerUnit,
                    Math.toDegrees(calAngle1), calPosition1, Math.toDegrees(angle2), position2);
        }
        schedule(launcher.turnTurretTo(0));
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
