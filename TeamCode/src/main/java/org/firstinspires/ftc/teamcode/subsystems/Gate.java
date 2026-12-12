package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Gate.CLOSED_POSITION;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Gate.OPEN_POSITION;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Gate.SERVO_NAME;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Stop between storage and the flywheel. Open it while the intake runs and everything stored goes to the shooter.
 * Unjam (the operator's) holds it open whatever open() / close() say; on release it goes back to what they said.
 */
public class Gate implements Subsystem {
    private final Servo servo;
    private boolean open = false;
    private boolean unjamming = false;
    private boolean pulsing = false; // Robot.pulse() holds it open

    public Gate(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, SERVO_NAME);
    }

    // ---- Commands ----

    public Command open() {
        return set(true);
    }

    public Command close() {
        return set(false);
    }

    /** Unjam on: hold the gate open. Off: back to open() / close()'s position. */
    public Command unjam(boolean on) {
        return instant(() -> {
            unjamming = on;
            send();
        }).requiring(servo);
    }

    /** For Robot.pulse(): hold the gate open while on, whatever open() / close() say. Not a command. */
    public void setPulsing(boolean on) {
        pulsing = on;
        send();
    }

    private Command set(boolean open) {
        return instant(() -> {
            this.open = open;
            send();
        }).requiring(servo);
    }

    private void send() {
        servo.setPosition(isOpen() ? OPEN_POSITION : CLOSED_POSITION);
    }

    /** Open now: by open(), or held open by unjam or a pulse. */
    public boolean isOpen() {
        return open || unjamming || pulsing;
    }

    @Override
    public void start() {
        open = unjamming = pulsing = false;
        servo.setPosition(CLOSED_POSITION);
    }

    @Override
    public void stop() {
        // Servos hold their last position; leave it
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        telemetry.addData("Gate", isOpen() ? (unjamming ? "OPEN (unjam)" : "OPEN") : "CLOSED");
    }
}
