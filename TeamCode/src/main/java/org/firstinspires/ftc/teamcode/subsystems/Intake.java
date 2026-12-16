package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Intake.DIRECTION;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Intake.FEED_POWER;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Intake.INTAKE_POWER;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Intake.MOTOR_NAME;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Intake.OUTTAKE_POWER;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Intake.UNJAM_POWER;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Intake rollers. The driver picks a mode (intake / outtake / off); feeding the shooter temporarily
 * runs it inward and then goes back to that mode. Unjam (the operator's) runs it outward over both, and on release
 * it goes back to feeding or the mode, whichever it was.
 */
public class Intake implements Subsystem {
    public enum Mode {
        OFF,
        INTAKE,
        OUTTAKE
    }

    private final DcMotorEx motor;
    private Mode mode = Mode.OFF;
    private boolean feeding = false;
    private boolean unjamming = false;
    private boolean pulsing = false;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setDirection(DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    // ---- Commands ----

    public Command intake() {
        return setMode(Mode.INTAKE);
    }

    public Command outtake() {
        return setMode(Mode.OUTTAKE);
    }

    public Command off() {
        return setMode(Mode.OFF);
    }

    /** Intake, or off if already intaking. Switches straight over from outtaking. */
    public Command toggleIntake() {
        return instant(() -> apply(mode == Mode.INTAKE ? Mode.OFF : Mode.INTAKE)).requiring(motor);
    }

    /** Outtake, or off if already outtaking. Switches straight over from intaking. */
    public Command toggleOuttake() {
        return instant(() -> apply(mode == Mode.OUTTAKE ? Mode.OFF : Mode.OUTTAKE)).requiring(motor);
    }

    /**
     * Push everything stored into the shooter at FEED_POWER (the intake drives the transfer) until
     * {@link #stopFeeding()}. The chosen mode is kept.
     */
    public Command feed() {
        return instant(() -> {
            feeding = true;
            sendPower();
        }).requiring(motor);
    }

    /** Unjam on: run outward at UNJAM_POWER over the mode and feeding. Off: back to whichever of those it was. */
    public Command unjam(boolean on) {
        return instant(() -> {
            unjamming = on;
            sendPower();
        }).requiring(motor);
    }

    /** Stop feeding and go back to the chosen mode. */
    public Command stopFeeding() {
        return instant(() -> apply(mode)).requiring(motor);
    }

    private Command setMode(Mode mode) {
        return instant(() -> apply(mode)).requiring(motor);
    }

    /**
     * For Robot.pulse(): on, run outward at OUTTAKE_POWER over feeding and the mode (unjam still wins). Not a
     * command: the pulse command calls it at its start.
     */
    public void startPulse() {
        pulsing = true;
        sendPower();
    }

    /**
     * End of Robot.pulse(): stop running outward and switch the mode to INTAKE, so it stays on. Feeding isn't
     * touched: while the driver still shoots it keeps feeding, and the intake carries on after they let go.
     */
    public void finishPulse() {
        pulsing = false;
        mode = Mode.INTAKE;
        sendPower();
    }

    private void apply(Mode mode) {
        this.mode = mode;
        feeding = false;
        sendPower();
    }

    /** Unjam first, then a pulse, then feeding, then the driver's mode. */
    private void sendPower() {
        double power;
        if (unjamming) power = UNJAM_POWER;
        else if (pulsing) power = OUTTAKE_POWER;
        else if (feeding) power = FEED_POWER;
        else power = mode == Mode.INTAKE ? INTAKE_POWER : mode == Mode.OUTTAKE ? OUTTAKE_POWER : 0;
        motor.setPower(power);
    }

    public Mode getMode() {
        return mode;
    }

    public boolean isFeeding() {
        return feeding;
    }

    public boolean isUnjamming() {
        return unjamming;
    }

    public boolean isPulsing() {
        return pulsing;
    }

    @Override
    public void stop() {
        unjamming = false;
        pulsing = false;
        apply(Mode.OFF);
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        telemetry.addData("Intake power", "%.2f", motor.getPower());
    }
}
