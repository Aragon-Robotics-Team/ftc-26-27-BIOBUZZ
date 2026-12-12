package org.firstinspires.ftc.teamcode.opmodes.tuning;

import static com.pedropathing.ivy.Scheduler.schedule;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.TURRET_MAX_ANGLE;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.TURRET_MIN_ANGLE;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.core.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.TurretServoMap;

import java.util.ArrayList;
import java.util.List;

/**
 * Tunes the turret automatically, in either TURRET_MODE. The result prints as lines to paste into
 * RobotConstants.Launcher. Check it in the Turret Tuner.
 *
 * <p>TURRET_MODE = POSITION (Axons in servo mode, the normal mode): there's no PID to tune, since the Axons hold their
 * own position. Instead it measures what the code needs to know about them:
 * 1. Rough map: ±ROUGH_DEG, like the Turret Tuner's triangle, so the rest starts from a map that's about right.
 * 2. Servo map: steps across ±SWEEP_DEG, once each way, reads the encoder at each point and fits the line
 *    (TURRET_SERVO_ZERO_POSITION, TURRET_SERVO_DEG_PER_UNIT). Also reports the worst point's miss from the line,
 *    and the play: how far apart the two directions land at the same position (gear backlash).
 * 3. Speed: a BIG_STEP_DEG step each way, how long it takes to get within TOLERANCE_DEG, peak speed, overshoot.
 * 4. Lag: the target sweeps at RAMP_DEG_PER_S (a quick robot turn) and the turret trails it; the delay is
 *    TURRET_SERVO_LEAD_S. Then the sweep again with that lead, to show how much it helps.
 * It doesn't find TURRET_RIGHT_SERVO_TRIM (nothing measures the servos fighting): feel for that in the Turret Tuner.
 *
 * <p>TURRET_MODE = CR_PID: finds the turret PID with step tests: the turret moves STEP_DEG, holds, and the move is scored
 * (overshoot, ringing, shaking, how close it ends up). Each trial is one step each way, ±STEP_DEG/2 around where the
 * turret starts, through the same PID loop the Launcher runs.
 * Start with the turret within 60° of forward (the encoder is absolute within that), with TURRET_ENCODER_ZERO set.
 *
 * 0. kS: ramps the power up slowly each way until the turret starts to move. That's the friction kS has to beat,
 *    so the PID doesn't stall a few degrees short of the target.
 * 1. P and D: raises P while the steps stay clean. When P overshoots, adds D (raising it) until the steps are clean
 *    again, then keeps raising P. Stops when D can't fix the overshoot or the turret starts to shake.
 * 2. I: only if the turret still stops short of the target. Raises I until it gets within the tolerance.
 *
 */
@Configurable
@TeleOp(name = "Turret Auto Tuner", group = "Tuning")
public class TurretAutoTuner extends LinearOpMode {
    public static double STEP_DEG = 45;             // each step, across where the turret starts
    public static double STEP_WINDOW_S = 1.5;       // how long to watch each step
    public static double PAUSE_S = 0.5;             // hold before the next step
    public static double MAX_OVERSHOOT_DEG = 1;
    public static double TOLERANCE_DEG = 1;         // close enough to count as on target
    public static double P_START = 0.1, P_GROWTH = 1.4;
    public static double D_START = 0.01, D_GROWTH = 1.5, D_MAX = 0.3;
    public static double I_START = 2, I_GROWTH = 1.6, I_MAX = 60;
    public static double SHAKE_POWER = 0.1;         // power reversals bigger than this while holding count as shaking
    public static int MAX_TRIALS = 25;
    public static double SAFE_ANGLE_DEG = 60;       // cut power past this, or the soft limits if tighter
    public static double KS_RAMP = 0.1;             // power per second while finding kS
    public static double KS_MOVE_DEG = 1;           // this far counts as moving
    public static double KS_MAX = 0.4;              // give up finding kS past this power
    // POSITION mode
    public static double ROUGH_DEG = 20;            // rough map from ±this
    public static double SWEEP_DEG = 90;            // servo map fitted across ±this (kept 10° inside the soft limits)
    public static double SWEEP_STEP_DEG = 15;
    public static double POINT_SETTLE_S = 0.7;      // wait at each point before reading the encoder
    public static double POINT_READ_S = 0.2;        // then average the encoder over this long
    public static double BIG_STEP_DEG = 90;         // speed test: a step this big each way
    public static double RAMP_DEG_PER_S = 90;       // lag test: how fast the target sweeps
    public static double RAMP_DEG = 120;            // lag test: across this much, centered on forward

    private Launcher launcher;
    private TelemetryManager panels;
    private double safeAngle;
    private double ks = 0;
    private final List<String> report = new ArrayList<>();
    private boolean aborted = false;

    /** How one set of gains handled a step each way (the worse of the two). */
    private static class TrialResult {
        double p, i, d;
        double overshootDeg;
        double settleSeconds = 0;   // last time outside the tolerance
        boolean settled = true;     // inside the tolerance for the end of the window
        double finalErrorDeg;       // mean |error| over the end of the window
        boolean ringing;            // swung back across the target more than once
        boolean shaking;            // power flipping back and forth while holding

        boolean clean() {
            return overshootDeg <= MAX_OVERSHOOT_DEG && !ringing && !shaking;
        }

        String describe() {
            return String.format("P %.3f I %.2f D %.4f: overshoot %.1f°, end error %.1f°, %s%s%s",
                    p, i, d, overshootDeg, finalErrorDeg,
                    settled ? String.format("settles %.2fs", settleSeconds) : "doesn't settle",
                    ringing ? ", rings" : "", shaking ? ", shakes" : "");
        }
    }

    @Override
    public void runOpMode() {
        double savedP = RobotConstants.Launcher.TURRET_KP;
        double savedI = RobotConstants.Launcher.TURRET_KI;
        double savedD = RobotConstants.Launcher.TURRET_KD;
        double savedS = RobotConstants.Launcher.TURRET_KS;
        Scheduler.reset();
        launcher = new Launcher(hardwareMap); // reads where the turret is from its absolute encoder
        safeAngle = Math.min(Math.toRadians(SAFE_ANGLE_DEG), Math.min(-TURRET_MIN_ANGLE, TURRET_MAX_ANGLE));
        panels = PanelsTelemetry.INSTANCE.getTelemetry();

        if (launcher.isTurretPositionMode()) {
            runPositionMode();
            return;
        }

        // Before start the turret is unpowered: turning it CCW by hand should make the angle go up.
        // Read straight from the encoder, since launcher.update() would run the turret loop.
        while (opModeInInit()) {
            panels.addLine("Turret Auto Tuner");
            panels.addLine("Turret near forward, nothing in its way. It will step " + Math.round(STEP_DEG / 2)
                    + "° each way, over and over.");
            panels.addLine("Press start. Press stop at any time to cut power.");
            panels.addData("Angle (deg)", Math.toDegrees(encoderAngle()));
            panels.update(telemetry);
        }
        waitForStart();
        setGains(0, 0, 0);
        launcher.update(); // pick up where the turret is now, without pushing it
        launcher.start();

        try {
            tune();
        } finally {
            RobotConstants.Launcher.TURRET_KP = savedP;
            RobotConstants.Launcher.TURRET_KI = savedI;
            RobotConstants.Launcher.TURRET_KD = savedD;
            RobotConstants.Launcher.TURRET_KS = savedS;
            Scheduler.reset();
        }
    }

    private void tune() {
        // ---- 0. kS ----
        // Twice each way, keeping the second: the first can just be the motor taking up the gear play
        double up = 0, down = 0;
        for (int direction : new int[]{1, 1, -1, -1}) {
            double power = breakaway(direction);
            if (aborted) return;
            if (Double.isNaN(power)) {
                report.add(String.format("The turret didn't move at %.2f power. Check for binding, or raise KS_MAX.", KS_MAX));
                finish();
                return;
            }
            if (direction > 0) up = power;
            else down = power;
        }
        setGains(0, 0, 0);
        launcher.update(); // catch up with where the ramps left the turret, without pushing it
        ks = (up + down) / 2;
        report.add(String.format("kS %.3f (starts moving at %.3f CCW, %.3f CW)", ks, up, down));

        double half = Math.toRadians(STEP_DEG / 2);
        // Get to one side first, so every scored step is the full STEP_DEG
        setGains(P_START, 0, 0);
        step(-half, "Moving to the start");
        if (aborted) return;

        // ---- 1. P and D ----
        double p = P_START, d = 0;
        TrialResult best = null;
        int trials = 0;
        while (trials++ < MAX_TRIALS) {
            TrialResult result = trial(p, 0, d);
            if (aborted) return;
            report.add(result.describe());
            if (result.clean()) {
                best = result;
                p *= P_GROWTH;
                continue;
            }
            if (result.shaking) break;
            // Overshoots or rings: more damping, same P
            d = d == 0 ? D_START : d * D_GROWTH;
            if (d > D_MAX) break;
        }
        if (best == null) {
            report.add("Even P_START overshoots. Lower P_START and run again.");
            finish();
            return;
        }

        // ---- 2. I, only if it stops short ----
        TrialResult chosen = best;
        if (!best.settled) {
            double i = I_START;
            while (trials++ < MAX_TRIALS && i <= I_MAX) {
                TrialResult result = trial(best.p, i, best.d);
                if (aborted) return;
                report.add(result.describe());
                if (!result.clean()) break;
                chosen = result;
                if (result.settled) break;
                i *= I_GROWTH;
            }
            if (!chosen.settled) report.add("Still stops short of the target: check for binding, or raise TOLERANCE_DEG.");
        }

        report.add("Paste into RobotConstants.Launcher:");
        report.add(String.format("public static double TURRET_KP = %.4f;", chosen.p));
        report.add(String.format("public static double TURRET_KI = %.4f;", chosen.i));
        report.add(String.format("public static double TURRET_KD = %.4f;", chosen.d));
        report.add(String.format("public static double TURRET_KS = %.4f;", ks));
        finish();
    }

    /** A step to +STEP_DEG/2 and back to -STEP_DEG/2 with these gains, scored as the worse of the two. */
    private TrialResult trial(double p, double i, double d) {
        setGains(p, i, d);
        double half = Math.toRadians(STEP_DEG / 2);
        String label = String.format("P %.3f I %.2f D %.4f", p, i, d);
        TrialResult there = step(half, label);
        if (aborted) return there;
        TrialResult back = step(-half, label);

        TrialResult result = new TrialResult();
        result.p = p;
        result.i = i;
        result.d = d;
        result.overshootDeg = Math.max(there.overshootDeg, back.overshootDeg);
        result.settled = there.settled && back.settled;
        result.settleSeconds = Math.max(there.settleSeconds, back.settleSeconds);
        result.finalErrorDeg = Math.max(there.finalErrorDeg, back.finalErrorDeg);
        result.ringing = there.ringing || back.ringing;
        result.shaking = there.shaking || back.shaking;
        return result;
    }

    /** Turn to the target, watch for STEP_WINDOW_S, then hold for PAUSE_S. */
    private TrialResult step(double target, String label) {
        TrialResult result = new TrialResult();
        double start = launcher.getTurretAngle();
        double direction = Math.signum(target - start);
        double tolerance = Math.toRadians(TOLERANCE_DEG);
        launcher.start(); // clears the integral from the last step
        schedule(launcher.turnTurretTo(target));

        double peak = 0, errorSum = 0, lastPower = 0;
        int lastSign = 0, crossings = 0, reversals = 0, errorSamples = 0;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < STEP_WINDOW_S + PAUSE_S) {
            launcher.update();
            Scheduler.execute();
            double angle = launcher.getTurretAngle();
            if (Math.abs(angle) > safeAngle) {
                aborted = true;
                report.add(String.format("Stopped: the turret got to %.1f°, past the %.1f° safety limit. "
                                + "Check that + power turns it CCW and the angle goes up CCW.",
                        Math.toDegrees(angle), Math.toDegrees(safeAngle)));
                finish();
                return result;
            }
            double t = timer.seconds();
            double error = target - angle;
            if (t < STEP_WINDOW_S) {
                peak = Math.max(peak, (angle - target) * direction); // past the target, in the step's direction
                if (Math.abs(error) > tolerance) {
                    result.settleSeconds = t;
                    int sign = (int) Math.signum(error);
                    if (lastSign != 0 && sign != lastSign) crossings++;
                    lastSign = sign;
                }
                if (t > STEP_WINDOW_S - 0.25) {
                    errorSum += Math.abs(error);
                    errorSamples++;
                }
                // Shaking: the power keeps reversing once it should be holding
                if (t > STEP_WINDOW_S / 2) {
                    double power = launcher.getTurretPower();
                    if (Math.abs(power) > SHAKE_POWER && Math.abs(lastPower) > SHAKE_POWER
                            && Math.signum(power) != Math.signum(lastPower)) reversals++;
                    if (Math.abs(power) > SHAKE_POWER) lastPower = power;
                }
            }
            panels.addLine(label);
            panels.addData("Target (deg)", Math.toDegrees(target));
            panels.addData("Actual (deg)", Math.toDegrees(angle));
            panels.update(telemetry);
        }
        if (!opModeIsActive()) aborted = true;

        result.overshootDeg = Math.toDegrees(Math.max(0, peak));
        // Settled if it was inside the tolerance for the last third of the window
        result.settled = result.settleSeconds < STEP_WINDOW_S * 2 / 3;
        result.finalErrorDeg = errorSamples > 0 ? Math.toDegrees(errorSum / errorSamples) : 0;
        result.ringing = crossings >= 2;
        result.shaking = reversals >= 3;
        return result;
    }

    /**
     * Ramp the power up from 0 in one direction until the turret moves KS_MOVE_DEG, then let it stop.
     * @return the power it started moving at, or NaN if it never did
     */
    private double breakaway(int direction) {
        double start = encoderAngle();
        double power = 0;
        boolean moved = false;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && power <= KS_MAX) {
            power = KS_RAMP * timer.seconds();
            launcher.setTurretPowerDirect(direction * power);
            double angle = encoderAngle();
            if (Math.abs(angle - start) > Math.toRadians(KS_MOVE_DEG)) {
                moved = true;
                break;
            }
            panels.addLine("Finding kS: ramping the power " + (direction > 0 ? "CCW" : "CW"));
            panels.addData("Power", direction * power);
            panels.addData("Moved (deg)", Math.toDegrees(angle - start));
            panels.update(telemetry);
        }
        launcher.setTurretPowerDirect(0);
        timer.reset();
        while (opModeIsActive() && timer.seconds() < 0.3) idle();
        if (!opModeIsActive()) aborted = true;
        return moved ? power : Double.NaN;
    }

    private double encoderAngle() {
        return launcher.readTurretAngle();
    }

    private void setGains(double p, double i, double d) {
        RobotConstants.Launcher.TURRET_KP = p;
        RobotConstants.Launcher.TURRET_KI = i;
        RobotConstants.Launcher.TURRET_KD = d;
        RobotConstants.Launcher.TURRET_KS = ks;
    }

    // ==== POSITION mode ====

    private void runPositionMode() {
        double savedZero = RobotConstants.Launcher.TURRET_SERVO_ZERO_POSITION;
        double savedScale = RobotConstants.Launcher.TURRET_SERVO_DEG_PER_UNIT;
        double savedLead = RobotConstants.Launcher.TURRET_SERVO_LEAD_S;
        double limit = Math.min(-TURRET_MIN_ANGLE, TURRET_MAX_ANGLE);
        double sweep = Math.max(Math.toRadians(5), Math.min(Math.toRadians(SWEEP_DEG), limit - Math.toRadians(10)));
        safeAngle = Math.min(sweep + Math.toRadians(20), limit);

        while (opModeInInit()) {
            panels.addLine("Turret Auto Tuner: POSITION mode (Axons in servo mode)");
            panels.addLine(String.format("Turret near forward, nothing in its way. It will swing up to ±%.0f° and"
                    + " sweep back and forth for about a minute.", Math.toDegrees(sweep)));
            panels.addLine("Turn the turret CCW by hand now: the angle must go up (else flip TURRET_ENCODER_REVERSED).");
            panels.addLine("Press start. Press stop at any time.");
            panels.addData("Angle (deg)", Math.toDegrees(encoderAngle()));
            panels.update(telemetry);
        }
        waitForStart();
        // A wrong map in the middle of being measured would look like a missed encoder wrap: don't re-pick wraps
        launcher.setTurretRewrapEnabled(false);
        launcher.setTurretTargetDirect(0, 0);
        launcher.start();

        try {
            tunePosition(sweep);
        } finally {
            RobotConstants.Launcher.TURRET_SERVO_ZERO_POSITION = savedZero;
            RobotConstants.Launcher.TURRET_SERVO_DEG_PER_UNIT = savedScale;
            RobotConstants.Launcher.TURRET_SERVO_LEAD_S = savedLead;
            Scheduler.reset();
        }
    }

    private void tunePosition(double sweep) {
        RobotConstants.Launcher.TURRET_SERVO_LEAD_S = 0;
        if (!hold(0, 1.0, "Going to forward")) return;

        // ---- 1. Rough map ----
        double rough = Math.min(Math.toRadians(ROUGH_DEG), sweep);
        double[] a = point(-rough, "Rough map");
        if (a == null) return;
        double[] b = point(rough, "Rough map");
        if (b == null) return;
        TurretServoMap.Calibration c = TurretServoMap.calibrate(a[0], a[1], b[0], b[1]);
        if (c == null) {
            report.add(String.format("The turret didn't move (%.1f° at %.3f, %.1f° at %.3f). Servos powered and"
                    + " programmed in servo mode?", Math.toDegrees(a[1]), a[0], Math.toDegrees(b[1]), b[0]));
            positionFinish();
            return;
        }
        applyMap(c);
        report.add(String.format("Rough map: zero %.4f, %.1f deg/unit", c.zero, c.degPerUnit));

        // ---- 2. Servo map, both ways ----
        int n = Math.max(1, (int) Math.round(sweep / Math.toRadians(SWEEP_STEP_DEG)));
        double step = sweep / n;
        double approach = Math.min(step / 2, Math.toRadians(5)); // start each pass from just past its first point
        double[][] up = new double[2 * n + 1][], down = new double[2 * n + 1][];
        if (!hold(-sweep - approach, POINT_SETTLE_S, "Servo map: to the start")) return;
        for (int k = -n; k <= n; k++) {
            up[k + n] = point(k * step, "Servo map, going CCW");
            if (up[k + n] == null) return;
        }
        if (!hold(sweep + approach, POINT_SETTLE_S, "Servo map: to the far end")) return;
        for (int k = n; k >= -n; k--) {
            down[k + n] = point(k * step, "Servo map, going CW");
            if (down[k + n] == null) return;
        }
        double[] positions = new double[2 * (2 * n + 1)], angles = new double[positions.length];
        double play = 0;
        for (int i = 0; i <= 2 * n; i++) {
            positions[2 * i] = up[i][0];
            angles[2 * i] = up[i][1];
            positions[2 * i + 1] = down[i][0];
            angles[2 * i + 1] = down[i][1];
            // Same position both ways (the map doesn't change during the sweep): going CCW it stops short, CW past
            play += (down[i][1] - up[i][1]) / (2 * n + 1);
        }
        c = TurretServoMap.fit(positions, angles);
        if (c == null) {
            report.add("Servo map: the sweep didn't move the turret. Servos powered?");
            positionFinish();
            return;
        }
        applyMap(c);
        report.add(String.format("Servo map across ±%.0f°: zero %.4f, %.1f deg/unit, worst point %.1f° off the line",
                Math.toDegrees(sweep), c.zero, c.degPerUnit, c.worstErrorDeg));
        report.add(String.format("Play (backlash): %.1f° between going CCW and CW%s", Math.toDegrees(play),
                Math.abs(Math.toDegrees(play)) > 2 ? ". That's a lot: check the gears / set screws" : ""));

        // ---- 3. Speed ----
        double half = Math.min(Math.toRadians(BIG_STEP_DEG / 2), sweep);
        if (!hold(-half, POINT_SETTLE_S, "Speed: to the start")) return;
        String there = bigStep(half);
        if (there == null) return;
        String back = bigStep(-half);
        if (back == null) return;
        report.add(String.format("%.0f° step CCW: %s", Math.toDegrees(2 * half), there));
        report.add(String.format("%.0f° step CW: %s", Math.toDegrees(2 * half), back));

        // ---- 4. Lag ----
        double rampHalf = Math.min(Math.toRadians(RAMP_DEG / 2), sweep);
        double rate = Math.toRadians(RAMP_DEG_PER_S);
        double[] before = rampBothWays(rampHalf, rate, "Lag: no lead");
        if (before == null) return;
        double lag = before[0];
        RobotConstants.Launcher.TURRET_SERVO_LEAD_S = Math.max(0, lag);
        double[] after = rampBothWays(rampHalf, rate, String.format("Lag: checking a %.3f s lead", Math.max(0, lag)));
        if (after == null) return;
        report.add(String.format("Tracking at %.0f°/s: trails by %.3f s (%.1f°); with that lead it's %.1f° off",
                RAMP_DEG_PER_S, lag, Math.toDegrees(before[1]), Math.toDegrees(after[1])));
        if (lag < 0 || lag > 0.3) report.add("That lag looks wrong: check the map, then run again.");

        report.add("Paste into RobotConstants.Launcher:");
        report.add(String.format("public static double TURRET_SERVO_ZERO_POSITION = %.4f;", c.zero));
        report.add(String.format("public static double TURRET_SERVO_DEG_PER_UNIT = %.1f;", c.degPerUnit));
        report.add(String.format("public static double TURRET_SERVO_LEAD_S = %.3f;", Math.max(0, lag)));
        positionFinish();
    }

    private void applyMap(TurretServoMap.Calibration c) {
        RobotConstants.Launcher.TURRET_SERVO_ZERO_POSITION = c.zero;
        RobotConstants.Launcher.TURRET_SERVO_DEG_PER_UNIT = c.degPerUnit;
    }

    /** Hold the turret at an angle for a while. False if stopped or past the safety limit. */
    private boolean hold(double angle, double seconds, String label) {
        launcher.setTurretTargetDirect(angle, 0);
        ElapsedTime timer = new ElapsedTime();
        while (timer.seconds() < seconds) {
            if (!positionLoop(label)) return false;
        }
        return true;
    }

    /**
     * Go to an angle, settle, then average the encoder: {servo position sent, measured angle (radians)}.
     * Null if stopped or past the safety limit.
     */
    private double[] point(double angle, String label) {
        if (!hold(angle, POINT_SETTLE_S, label)) return null;
        double sum = 0;
        int count = 0;
        ElapsedTime timer = new ElapsedTime();
        while (timer.seconds() < POINT_READ_S || count == 0) {
            if (!positionLoop(label)) return null;
            sum += launcher.getTurretAngle();
            count++;
        }
        return new double[] {launcher.getTurretServoPosition(), sum / count};
    }

    /** Step to the target and watch: how long it takes to get there and stay, peak speed, overshoot. Null if aborted. */
    private String bigStep(double target) {
        double start = launcher.getTurretAngle();
        double direction = Math.signum(target - start);
        double tolerance = Math.toRadians(TOLERANCE_DEG);
        launcher.setTurretTargetDirect(target, 0);
        ElapsedTime timer = new ElapsedTime();
        double lastOutside = 0, peakPast = 0, peakSpeed = 0, lastAngle = start, lastT = 0;
        while (timer.seconds() < STEP_WINDOW_S) {
            if (!positionLoop(String.format("Speed: step to %.0f°", Math.toDegrees(target)))) return null;
            double t = timer.seconds(), angle = launcher.getTurretAngle();
            if (Math.abs(target - angle) > tolerance) lastOutside = t;
            peakPast = Math.max(peakPast, (angle - target) * direction);
            if (t > lastT) peakSpeed = Math.max(peakSpeed, Math.abs(angle - lastAngle) / (t - lastT));
            lastAngle = angle;
            lastT = t;
        }
        if (!hold(target, PAUSE_S, "Speed")) return null;
        boolean settled = lastOutside < STEP_WINDOW_S * 2 / 3;
        return String.format("%s, peak %.0f°/s, overshoot %.1f°, ends %.1f° off",
                settled ? String.format("within %.1f° after %.2f s", TOLERANCE_DEG, lastOutside)
                        : String.format("not within %.1f° after %.1f s", TOLERANCE_DEG, STEP_WINDOW_S),
                Math.toDegrees(peakSpeed), Math.toDegrees(Math.max(0, peakPast)), Math.toDegrees(target - lastAngle));
    }

    /**
     * Sweep the target from -half to +half and back at this rate, and measure how far the turret trails it over the
     * middle half of each sweep: {lag (s), mean |error| (radians)}. Null if aborted.
     */
    private double[] rampBothWays(double half, double rate, String label) {
        double lagSum = 0, errorSum = 0;
        int count = 0;
        for (int direction : new int[] {1, -1}) {
            double from = -direction * half;
            if (!hold(from, POINT_SETTLE_S, label + ": to the start")) return null;
            double duration = 2 * half / rate;
            ElapsedTime timer = new ElapsedTime();
            while (timer.seconds() < duration) {
                double t = timer.seconds();
                double target = from + direction * rate * t;
                launcher.setTurretTargetDirect(target, direction * rate);
                if (!positionLoop(label)) return null;
                if (t > duration / 4 && t < duration * 3 / 4) {
                    double error = target - launcher.getTurretAngle();
                    lagSum += error / (direction * rate);
                    errorSum += Math.abs(error);
                    count++;
                }
            }
            if (!hold(-from, PAUSE_S, label)) return null;
        }
        if (count == 0) return new double[] {0, 0};
        return new double[] {lagSum / count, errorSum / count};
    }

    /** One loop: update the launcher, check the safety limit, show progress. False if stopped or aborted. */
    private boolean positionLoop(String label) {
        if (!opModeIsActive()) {
            aborted = true;
            return false;
        }
        launcher.update();
        double angle = launcher.getTurretAngle();
        if (Math.abs(angle) > safeAngle) {
            aborted = true;
            report.add(String.format("Stopped: the turret got to %.1f°, past the %.1f° safety limit. Check"
                            + " TURRET_ENCODER_REVERSED (CCW must read up) and the servo map, then run again.",
                    Math.toDegrees(angle), Math.toDegrees(safeAngle)));
            positionFinish();
            return false;
        }
        panels.addLine(label);
        panels.addData("Target (deg)", Math.toDegrees(launcher.getTurretTargetAngle()));
        panels.addData("Actual (deg)", Math.toDegrees(angle));
        panels.addData("Servo position", launcher.getTurretServoPosition());
        for (String line : report) panels.addLine(line);
        panels.update(telemetry);
        return true;
    }

    /** Park the turret forward and keep the result on screen until stop. */
    private void positionFinish() {
        launcher.setTurretTargetDirect(0, 0);
        while (opModeIsActive()) {
            launcher.update();
            for (String line : report) panels.addLine(line);
            panels.update(telemetry);
            sleep(50);
        }
    }

    /** Leave the turret off and keep the result on screen until stop. */
    private void finish() {
        Scheduler.reset();
        launcher.setTurretPowerDirect(0);
        while (opModeIsActive()) {
            for (String line : report) panels.addLine(line);
            panels.update(telemetry);
            sleep(100);
        }
    }
}
