package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.FLYWHEEL_COAST_TIME_CONSTANT;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.FLYWHEEL_KS;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.FLYWHEEL_KV;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.FLYWHEEL_OBSERVER_BANDWIDTH;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.FLYWHEEL_TIME_CONSTANT;

/**
 * Model-assisted flywheel velocity observer from raw encoder position ticks (Dec 10).
 * <p>
 * The REV Hub's {@code getVelocity()} averages a 28-CPR encoder over a wide firmware window (~80-100 ms lag), which
 * makes rapid recovery overshoot and causes hood compensation to react after a ball has already left. This observer
 * keeps a two-state estimate {@code [position, velocity]}:
 * <ol>
 *   <li><b>Predict</b>: advances velocity using the motor's first-order voltage model ({@code kV}, {@code kS},
 *       {@code FLYWHEEL_TIME_CONSTANT}) from the power applied over {@code dt}, and integrates position trapezoidally.</li>
 *   <li><b>Correct</b>: corrects both states from the exact {@code getCurrentPosition()} tick count using critically
 *       damped discrete pole placement ({@code z = exp(-omega * dt)}), which is unconditionally stable at any loop
 *       rate and keeps 28-CPR quantization jitter small without adding firmware window lag.</li>
 * </ol>
 * Gains are read from {@code RobotConstants.Launcher} each call so {@code FlywheelTuner} can adjust them live.
 * No hardware, so it is unit tested.
 */
public class FlywheelVelocityObserver {
    /** Re-seed cleanly if a loop pause exceeds this many seconds. */
    private static final double MAX_DT_S = 0.25;

    private boolean initialized = false;
    private double posEstimate = 0; // ticks
    private double velEstimate = 0; // ticks/sec

    public void reset() {
        initialized = false;
        posEstimate = 0;
        velEstimate = 0;
    }

    /**
     * Advance the observer by one loop.
     *
     * @param positionTicks current encoder count from {@code flywheel.getCurrentPosition()}
     * @param appliedPower  motor power (0..1) that was applied during the elapsed {@code dt}
     * @param batteryVolts  battery voltage during the elapsed {@code dt}
     * @param dt            seconds since the previous call
     * @return estimated velocity in ticks/sec
     */
    public double update(double positionTicks, double appliedPower, double batteryVolts, double dt) {
        if (!initialized || dt <= 0 || dt > MAX_DT_S) {
            posEstimate = positionTicks;
            if (!initialized) velEstimate = 0;
            initialized = true;
            return velEstimate;
        }

        // 1. Predict velocity from the 1st-order motor model, then integrate position
        double velPred = predictVelocity(velEstimate, appliedPower, batteryVolts, dt);
        double posPred = posEstimate + 0.5 * (velEstimate + velPred) * dt;

        // 2. Critically damped discrete observer poles at z = theta = exp(-omega * dt):
        //    alpha = 1 - theta^2, beta = (1 - theta)^2 (unconditionally stable for any dt > 0)
        double omega = Math.max(1.0, FLYWHEEL_OBSERVER_BANDWIDTH);
        double theta = Math.exp(-omega * dt);
        double alpha = 1.0 - theta * theta;
        double beta = (1.0 - theta) * (1.0 - theta);

        double residual = positionTicks - posPred;
        posEstimate = posPred + alpha * residual;
        velEstimate = Math.max(0, velPred + (beta / dt) * residual);
        return velEstimate;
    }

    private static double predictVelocity(double velocity, double appliedPower, double batteryVolts, double dt) {
        if (appliedPower <= 0 || FLYWHEEL_KV <= 0) {
            double tauCoast = Math.max(0.05, FLYWHEEL_COAST_TIME_CONSTANT);
            return velocity * Math.exp(-dt / tauCoast);
        }
        double volts = batteryVolts > 6 ? batteryVolts : 12.0;
        double powerAt12V = appliedPower * (volts / 12.0);
        double equilibrium = Math.max(0, (powerAt12V - FLYWHEEL_KS) / FLYWHEEL_KV);
        double tau = Math.max(0.02, FLYWHEEL_TIME_CONSTANT);
        return velocity + (equilibrium - velocity) * (1.0 - Math.exp(-dt / tau));
    }

    public double getVelocity() {
        return velEstimate;
    }
}
