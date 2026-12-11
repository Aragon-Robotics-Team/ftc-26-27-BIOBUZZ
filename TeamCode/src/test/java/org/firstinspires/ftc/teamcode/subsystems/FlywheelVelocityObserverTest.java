package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.RobotConstants;
import org.firstinspires.ftc.teamcode.core.RobotConstants.Launcher.FlywheelControl;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayDeque;
import java.util.Deque;

public class FlywheelVelocityObserverTest {
    private static final double TOP_SPEED_12V = 1600; // ticks/sec (~goBILDA 6000 RPM loaded)
    private static final double TAU = 0.4;
    private static final double TAU_COAST = 1.5;

    private FlywheelControl savedControl;
    private double savedKv, savedKs, savedKp, savedKpBelow, savedKpAbove, savedTau, savedTauCoast, savedBw;

    @Before
    public void save() {
        savedControl = RobotConstants.Launcher.FLYWHEEL_CONTROL;
        savedKv = RobotConstants.Launcher.FLYWHEEL_KV;
        savedKs = RobotConstants.Launcher.FLYWHEEL_KS;
        savedKp = RobotConstants.Launcher.FLYWHEEL_KP;
        savedKpBelow = RobotConstants.Launcher.FLYWHEEL_KP_BELOW;
        savedKpAbove = RobotConstants.Launcher.FLYWHEEL_KP_ABOVE;
        savedTau = RobotConstants.Launcher.FLYWHEEL_TIME_CONSTANT;
        savedTauCoast = RobotConstants.Launcher.FLYWHEEL_COAST_TIME_CONSTANT;
        savedBw = RobotConstants.Launcher.FLYWHEEL_OBSERVER_BANDWIDTH;

        RobotConstants.Launcher.FLYWHEEL_KV = 1.0 / TOP_SPEED_12V;
        RobotConstants.Launcher.FLYWHEEL_KS = 0.003;
        RobotConstants.Launcher.FLYWHEEL_KP = 0.0038;
        RobotConstants.Launcher.FLYWHEEL_KP_BELOW = 0.008;
        RobotConstants.Launcher.FLYWHEEL_KP_ABOVE = 0.003;
        RobotConstants.Launcher.FLYWHEEL_TIME_CONSTANT = TAU;
        RobotConstants.Launcher.FLYWHEEL_COAST_TIME_CONSTANT = TAU_COAST;
        RobotConstants.Launcher.FLYWHEEL_OBSERVER_BANDWIDTH = 35.0;
    }

    @After
    public void restore() {
        RobotConstants.Launcher.FLYWHEEL_CONTROL = savedControl;
        RobotConstants.Launcher.FLYWHEEL_KV = savedKv;
        RobotConstants.Launcher.FLYWHEEL_KS = savedKs;
        RobotConstants.Launcher.FLYWHEEL_KP = savedKp;
        RobotConstants.Launcher.FLYWHEEL_KP_BELOW = savedKpBelow;
        RobotConstants.Launcher.FLYWHEEL_KP_ABOVE = savedKpAbove;
        RobotConstants.Launcher.FLYWHEEL_TIME_CONSTANT = savedTau;
        RobotConstants.Launcher.FLYWHEEL_COAST_TIME_CONSTANT = savedTauCoast;
        RobotConstants.Launcher.FLYWHEEL_OBSERVER_BANDWIDTH = savedBw;
    }

    private static double stepPlant(double velocity, double power, double volts, double dt) {
        if (power <= 0) return velocity * Math.exp(-dt / TAU_COAST);
        double eq = Math.max(0, (power * volts / 12.0 - RobotConstants.Launcher.FLYWHEEL_KS)
                / RobotConstants.Launcher.FLYWHEEL_KV);
        return velocity + (eq - velocity) * (1 - Math.exp(-dt / TAU));
    }

    @Test
    public void tracksSpinUpAndSteadyStateWithIntegerTickQuantization() {
        for (double dt : new double[]{0.01, 0.02, 0.04}) {
            FlywheelVelocityObserver obs = new FlywheelVelocityObserver();
            double truePos = 0, trueVel = 0, power = 0.6, volts = 12.4;
            obs.update(0, 0, volts, dt);

            double maxHoldError = 0;
            for (double t = dt; t <= 2.0; t += dt) {
                double nextVel = stepPlant(trueVel, power, volts, dt);
                truePos += 0.5 * (trueVel + nextVel) * dt;
                trueVel = nextVel;
                double est = obs.update(Math.floor(truePos), power, volts, dt);
                if (t > 1.2) maxHoldError = Math.max(maxHoldError, Math.abs(est - trueVel));
            }
            assertTrue("dt=" + dt + " hold error=" + maxHoldError, maxHoldError < 15);
        }
    }

    @Test
    public void catchesSuddenBallDropMuchFasterThan100msHubWindow() {
        double dt = 0.02;
        double volts = 12.0;
        double holdSpeed = 900;
        double holdPower = RobotConstants.Launcher.FLYWHEEL_KS + RobotConstants.Launcher.FLYWHEEL_KV * holdSpeed;
        FlywheelVelocityObserver obs = new FlywheelVelocityObserver();

        double truePos = 0, trueVel = holdSpeed;
        Deque<Double> posHistory = new ArrayDeque<>(); // 5 loops = 100 ms moving average, like REV Hub getVelocity()
        obs.update(0, holdPower, volts, dt);
        posHistory.addLast(0.0);

        // Settle for 0.5 s
        for (int i = 0; i < 25; i++) {
            truePos += trueVel * dt;
            double ticks = Math.floor(truePos);
            obs.update(ticks, holdPower, volts, dt);
            posHistory.addLast(ticks);
            if (posHistory.size() > 6) posHistory.removeFirst();
        }

        // Ball hits the flywheel: instantaneous -150 ticks/s drop
        trueVel -= 150;
        double obsAfter40ms = 0, hubAfter40ms = 0;
        for (int i = 1; i <= 2; i++) {
            double nextVel = stepPlant(trueVel, holdPower, volts, dt);
            truePos += 0.5 * (trueVel + nextVel) * dt;
            trueVel = nextVel;
            double ticks = Math.floor(truePos);
            obsAfter40ms = obs.update(ticks, holdPower, volts, dt);
            posHistory.addLast(ticks);
            double oldTicks = posHistory.removeFirst();
            hubAfter40ms = (ticks - oldTicks) / (5 * dt);
        }

        double obsError = Math.abs(obsAfter40ms - trueVel);
        double hubError = Math.abs(hubAfter40ms - trueVel);
        assertTrue("observer error " + obsError + " should beat 100ms window error " + hubError,
                obsError < hubError * 0.5);
    }

    @Test
    public void prototypeRecoversFasterWithMinimalOvershootComparedToLaggedHybrid() {
        double dt = 0.02;
        double target = 900;
        double volts = 12.0;

        // Baseline: HYBRID + 100 ms delayed velocity reading (matching the Nov 10 logs)
        RobotConstants.Launcher.FLYWHEEL_CONTROL = FlywheelControl.HYBRID;
        RecoveryStats lagged = simulateBallRecovery(target, volts, dt, false);

        // Prototype: ASYMMETRIC_P + FlywheelVelocityObserver (position ticks, no hub velocity window lag)
        RobotConstants.Launcher.FLYWHEEL_CONTROL = FlywheelControl.ASYMMETRIC_P;
        RecoveryStats proto = simulateBallRecovery(target, volts, dt, true);

        double laggedOvershoot = Math.max(0, lagged.peak - target);
        double protoOvershoot = Math.max(0, proto.peak - target);
        assertTrue("prototype should recover faster after 100 ms: proto=" + proto.velAt100ms
                + " lagged=" + lagged.velAt100ms, proto.velAt100ms > lagged.velAt100ms);
        assertTrue("prototype overshoot " + protoOvershoot + " should stay tiny (< 15 ticks/s)",
                protoOvershoot < 15);
        assertTrue("prototype overshoot " + protoOvershoot + " should be well below 100ms-lagged HYBRID " + laggedOvershoot,
                protoOvershoot < laggedOvershoot * 0.5);
    }

    @Test
    public void longLoopPauseDoesNotSpikeVelocity() {
        FlywheelVelocityObserver obs = new FlywheelVelocityObserver();
        obs.update(0, 0.5, 12.0, 0.02);
        obs.update(18, 0.5, 12.0, 0.02);
        double before = obs.getVelocity();
        double afterPause = obs.update(500, 0.5, 12.0, 0.5); // > MAX_DT_S: re-seeds position without spiking
        assertEquals(before, afterPause, 1e-9);
    }

    private static class RecoveryStats {
        double peak;
        double velAt100ms;
    }

    private static RecoveryStats simulateBallRecovery(double target, double volts, double dt, boolean useObserver) {
        FlywheelController controller = new FlywheelController();
        FlywheelVelocityObserver obs = new FlywheelVelocityObserver();
        Deque<Double> velDelayLine = new ArrayDeque<>(); // 5 loops = 100 ms pure lag (matching Nov 10 logs)

        double truePos = 0, trueVel = target;
        double power = RobotConstants.Launcher.FLYWHEEL_KS + RobotConstants.Launcher.FLYWHEEL_KV * target;
        obs.update(0, power, volts, dt);
        for (int i = 0; i < 5; i++) velDelayLine.addLast(target);

        for (int i = 0; i < 20; i++) {
            truePos += trueVel * dt;
            obs.update(Math.floor(truePos), power, volts, dt);
            velDelayLine.addLast(trueVel);
            velDelayLine.removeFirst();
        }

        // Ball pulls speed down by 140 ticks/s; watch recovery over 0.6 s
        trueVel -= 140;
        RecoveryStats stats = new RecoveryStats();
        stats.peak = trueVel;
        for (int i = 1; i <= 30; i++) {
            double nextVel = stepPlant(trueVel, power, volts, dt);
            truePos += 0.5 * (trueVel + nextVel) * dt;
            trueVel = nextVel;
            stats.peak = Math.max(stats.peak, trueVel);
            if (i == 5) stats.velAt100ms = trueVel;

            double observed = obs.update(Math.floor(truePos), power, volts, dt);
            velDelayLine.addLast(trueVel);
            double lagged = velDelayLine.removeFirst();
            double measured = useObserver ? observed : lagged;
            power = controller.power(target, measured, volts, dt);
        }
        return stats;
    }
}
