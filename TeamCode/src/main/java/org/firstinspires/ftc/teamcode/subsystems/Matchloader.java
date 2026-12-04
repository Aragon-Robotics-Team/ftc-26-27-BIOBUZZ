package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.DOWN_POSITION;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.LEFT_REVERSED;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.LEFT_SERVO_NAME;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.RIGHT_REVERSED;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.RIGHT_SERVO_NAME;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.RIGHT_TRIM;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Matchloader.UP_POSITION;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Bar across the front of the intake that swings down for matchloading. A servo on each side, mirrored: the reversed
 * one makes the same position mean the same bar angle on both sides, so they never twist the bar.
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
        setPosition(down ? DOWN_POSITION : UP_POSITION);
    }

    /** Both servos to this position (the right one trimmed by RIGHT_TRIM), e.g. from the Matchloader Tuner. */
    public void setPosition(double position) {
        left.setPosition(Range.clip(position, 0, 1));
        right.setPosition(Range.clip(position + RIGHT_TRIM, 0, 1));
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
