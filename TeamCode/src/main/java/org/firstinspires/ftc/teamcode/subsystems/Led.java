package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Led.FLASH_MS;
import static org.firstinspires.ftc.teamcode.core.RobotConstants.Led.SERVO_NAME;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * goBILDA RGB Indicator Light (PWM). Shows whether a shot right now would go in the hive:
 * blue = flywheel off, green = ready to shoot (there's a shot, flywheel at speed, turret on target),
 * red = spinning up or aiming, off = no shot from here.
 * orange (over all of those) = the turret is held at a soft limit, so turn the robot.
 * flash() shows white briefly to confirm a button press.
 * Optional: with no "led" in the robot configuration, it does nothing.
 */
public class Led implements Subsystem {
    // Servo positions from goBILDA's chart (default 600-2400 us servo range). Colors blend in between.
    private static final double OFF = 0.0;
    private static final double RED = 0.28; // chart says 0.277, which sits right on the "off" cutoff
    private static final double ORANGE = 0.333;
    private static final double GREEN = 0.5;
    private static final double BLUE = 0.611;
    private static final double WHITE = 1.0;

    private final Servo light; // null when the light isn't in the configuration
    private final Launcher launcher;
    private final ElapsedTime flashTimer = new ElapsedTime();
    private boolean flashing = false;

    public Led(HardwareMap hardwareMap, Launcher launcher) {
        light = hardwareMap.tryGet(Servo.class, SERVO_NAME);
        this.launcher = launcher;
    }

    // ---- Commands ----

    /** Show white for a moment, e.g. after the hive target changes. */
    public Command flash() {
        return instant(() -> {
            flashing = true;
            flashTimer.reset();
        });
    }

    @Override
    public void update() {
        if (flashing && flashTimer.milliseconds() > FLASH_MS) flashing = false;
        if (light != null) light.setPosition(color());
    }

    private double color() {
        if (flashing) return WHITE;
        if (launcher.isTurretAtLimit()) return ORANGE;
        switch (launcher.getStatus()) {
            case READY: return GREEN;
            case SPINNING_UP:
            case AIMING: return RED;
            case NO_SHOT: return OFF;
            default: return BLUE;
        }
    }

    @Override
    public void stop() {
        if (light != null) light.setPosition(OFF);
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        if (light == null) telemetry.addData("LED", "not in the configuration");
        else telemetry.addData("LED position", "%.3f", light.getPosition());
    }
}
