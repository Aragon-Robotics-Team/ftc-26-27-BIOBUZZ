package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.LEFT_DOWN_POSITION;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.LEFT_REVERSED;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.LEFT_SERVO_NAME;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.LEFT_UP_POSITION;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.RIGHT_DOWN_POSITION;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.RIGHT_REVERSED;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.RIGHT_SERVO_NAME;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.RIGHT_UP_POSITION;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Bar across the front of the intake that swings down for matchloading. A servo on each side, mirrored (one is
 * reversed). Each has its own up and down position so any horn misalignment is tuned out directly.
 */
public class Matchloader implements Subsystem {
    private final Servo left, right;
    private boolean down = false;

    public Matchloader(HardwareMap hardwareMap) {
        left = hardwareMap.get(Servo.class, LEFT_SERVO_NAME);
        right = hardwareMap.get(Servo.class, RIGHT_SERVO_NAME);
        left.setDirection(LEFT_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        right.setDirection(RIGHT_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    public Command down() {
        return set(true);
    }

    public Command up() {
        return set(false);
    }

    public Command toggle() {
        return instant(() -> apply(!down)).requiring(left, right);
    }

    private Command set(boolean down) {
        return instant(() -> apply(down)).requiring(left, right);
    }

    private void apply(boolean down) {
        this.down = down;
        if (down) setPositions(LEFT_DOWN_POSITION, RIGHT_DOWN_POSITION);
        else setPositions(LEFT_UP_POSITION, RIGHT_UP_POSITION);
    }

    /** Each servo to its own position, e.g. from the Matchloader Tuner. */
    public void setPositions(double leftPosition, double rightPosition) {
        left.setPosition(Range.clip(leftPosition, 0, 1));
        right.setPosition(Range.clip(rightPosition, 0, 1));
    }

    public boolean isDown() {
        return down;
    }

    @Override
    public void start() {
        apply(false); // starts up
    }

    @Override
    public void stop() {
        // Servos hold their last position
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        telemetry.addData("Matchloader", down ? "DOWN" : "UP");
    }
}
