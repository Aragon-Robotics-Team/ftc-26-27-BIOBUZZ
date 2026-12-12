package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Drivetrain, localizer and path-following config. Each block has the same shape the Pedro tuners print,
 * so paste their output over it. Run them in order (see Tuning): Mecanum Tuner, Pinpoint Tuner, Foresight Tuner.
 * While PODS_SWAPPED is true, skip the Pinpoint Tuner: it doesn't know about the swap. See localizerConfig.
 */
public class Constants {
    // goBILDA 435 RPM mecanum, 104 mm wheels: 93 in/s free at 12 V
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.backLeftName.set("leftRear");
        c.frontRightName.set("rightFront");
        c.backRightName.set("rightRear");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    /**
     * The pod cables are in each other's Pinpoint ports (strafe pod on X, forward pod on Y), and the code undoes it:
     * see SwappedPodsPinpointLocalizer. Set false if the cables are ever put the right way round, then run the
     * Pinpoint Tuner and paste its output over localizerConfig.
     */
    public static final boolean PODS_SWAPPED = true;

    /*
     * Set these five (PODS_SWAPPED, the offsets and the directions) with the Odometry Setup OpMode (Tuning): push the
     * robot forward, push it left, spin it, and it works them out from the pods' raw counts and prints them to paste
     * here. Don't flip them by hand: with the swap, which setting moves which axis isn't obvious.
     * With PODS_SWAPPED, the X port holds the strafe pod and the Y port the forward pod, and the offsets go to the
     * other port: xPodOffset = the strafe pod's forward offset, yPodOffset = MINUS the forward pod's left one.
     * The values below are guesses from before Odometry Setup existed (forward read backward on the robot with them).
     */
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-6.84); // strafe pod (on the X port): 4.8 in behind the center
        c.yPodOffset.set(-4.16); // forward pod (on the Y port): 5.0 in left of the center, negated
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);   // strafe pod: must count up moving right
        // Dec 11: REVERSED read forward as backward on the robot, so flipped
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);   // forward pod: must count up moving forward
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.27232908107134046);
                Controller secondaryTranslationalForward = Controller.proportional(0.10061831868879594);
                Controller primaryTranslationalLateral = Controller.proportional(0.4593751113521609);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1697268289155812);

                // Not the tuner's Controller.piecewise: see twoSlope. Keep this when pasting new tuner output
                c.forwardTranslational.set(twoSlope(secondaryTranslationalForward, primaryTranslationalForward));
                c.strafeTranslational.set(twoSlope(secondaryTranslationalLateral, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.010290518588093182));
                c.brake.set(Controller.proportionalFeedforward(0.008746940799879204));

                // Fine at the 20 ms Auto loop; rings at about 4 Hz if the loop gets slower than about 40 ms (then ~1.6)
                c.headingFeedback.set(Controller.proportional(4.008601635578677));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05119995476703657, 0.005495822160256111));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09240553278662739, 0.08164467944008973));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015046844948928347, 0.0015172981998579245));

                c.maxAchievableForwardVelocity.set(90.74333815072183);
                c.maxAchievableStrafeVelocity.set(75.81656408044174);
                c.naturalForwardDeceleration.set(31.90180721580304);
                c.naturalStrafeDeceleration.set(67.51615368616619);
            }
    );

    /**
     * The tuner's two translational gains with no jump between them: small on the first 2.5 in of error, large on the
     * rest. Controller.piecewise puts the whole error on the large gain past 2.5 in, so a steady sideways load (a curve
     * at speed) between the two gains' outputs there has no point to settle on, and the drive buzzes on that edge.
     */
    static Controller twoSlope(Controller small, Controller large) {
        return (target, error) -> {
            double edge = Math.copySign(Math.min(Math.abs(error), 2.5), error);
            return small.calculate(target, edge) + large.calculate(target, error - edge);
        };
    }

    public static Mecanum drivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    public static Localizer localizer(HardwareMap hardwareMap) {
        return localizer(hardwareMap, localizerConfig, PODS_SWAPPED);
    }

    /** A Pinpoint localizer with this config, with the swap fix if the pod cables are swapped (Odometry Setup). */
    public static Localizer localizer(HardwareMap hardwareMap, PinpointConfig config, boolean podsSwapped) {
        return podsSwapped
                ? new SwappedPodsPinpointLocalizer(hardwareMap, config)
                : new PinpointLocalizer(hardwareMap, config);
    }

    public static Foresight foresight() {
        return new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap h) {
        return new Follower(
                localizer(h),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
