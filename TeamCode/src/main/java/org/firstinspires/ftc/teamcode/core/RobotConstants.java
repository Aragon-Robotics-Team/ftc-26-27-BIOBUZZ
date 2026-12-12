package org.firstinspires.ftc.teamcode.core;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/** Every robot tunable and hardware name in one place. Drivetrain / localizer config lives in pedro.Constants. */
public class RobotConstants {
    public static class Drive {
        public static double SLOW_MODE_SCALE = 0.2; // Nov 9

        /** How the TeleOp right stick turns the robot. */
        public enum TurnMode {
            TWIN_STICK, // the intake turns to face where the right stick points, and holds that heading when let go
            RATE,       // right stick x sets the turn speed
            RATE_SNAP   // like RATE, but driving hard with the stick centered lines the robot up with the drive direction
        }
        public static TurnMode TURN_MODE = TurnMode.RATE; // Oct 26: normal turning for now, TWIN_STICK once the heading PID is tuned

        // ---- Twin stick heading hold ----
        // The right stick sets a new heading only when pushed further than this, so its spring-back to center
        // when let go doesn't
        public static double HEADING_STICK_THRESHOLD = 0.5;
        // Radians counter-clockwise from the front of the robot (Pedro +x) to the intake. The intake is on the front.
        public static double INTAKE_HEADING_OFFSET = 0;
        // From the measured turn (Foresight heading system ID: 9.62 rad/s per unit turn power, 0.116 s lag) with the
        // command a loop behind the Pinpoint, simulated at a 20 ms loop: 90° in 0.45 s with no overshoot, a degree or
        // two short when wheel friction holds it. Still about 5° overshoot at a 40 ms loop; past kP 2.5 that grows to 10°
        public static double HEADING_KP = 2.0;        // turn power per radian of error
        public static double HEADING_KI = 0;          // turn power per radian-second
        public static double HEADING_KD = 0.2;        // turn power per radian/sec of turn speed
        public static double HEADING_MAX_POWER = 1.0; // full power: get to the heading as fast as possible

        // ---- Rate turning with heading snap (TurnMode.RATE_SNAP) ----
        // Mecanum is slower driving off its own axis (about 8% at 5° off, 15% at 10°). With the turn stick centered and
        // the drive stick pushed hard, a heading this close to the drive direction (nose or tail first) is turned onto
        // it with the heading PID above. TODO: tune
        public static double SNAP_ENTER = Math.toRadians(10);
        public static double SNAP_EXIT = Math.toRadians(13);  // stays snapped until this far off, so it doesn't flicker
        // Drive stick (after slow mode) below this never snaps: the wheels aren't at full power, so there's no speed to gain
        public static double SNAP_MIN_DRIVE = 0.8;
        // Turning takes wheel power too, so the snap turns gently instead of slowing the robot down to do it
        public static double SNAP_MAX_TURN = 0.3;
        public static double TURN_DEADBAND = 0.05;            // turn stick within this counts as centered
    }

    public static class Intake {
        public static String MOTOR_NAME = "intake";
        public static DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE; // Oct 26

        public static double INTAKE_POWER = 1.0;
        public static double OUTTAKE_POWER = -1.0;
        // While shooting. The intake drives the transfer, so this sets how fast balls go into the flywheel. Lowered from
        // 1.0 (Nov 9): at full power balls came 0.13 s apart and the flywheel needs 0.2-0.5 s to recover from each one
        public static double FEED_POWER = 0.75;
        // While the operator holds unjam (gamepad 2 cross in TeleOp): pushes balls back out the front. Takes priority
        // over the driver's mode and over feeding
        public static double UNJAM_POWER = -1.0;
        // Pulse (TeleOp gamepad 1 circle): gate held open and the intake at OUTTAKE_POWER for this long, then the
        // intake goes to intake mode and stays on. A quick back-and-forth to shake a stuck ball loose while shooting
        public static double PULSE_MS = 150; // was 200 (Dec 11): too long
        // Auto at a flower (AutoRoutine.intakeAtFlower): push in for up to FLOWER_PUSH_MS, then hold there this long
        // with the intake on (Dec 12: 3 s, it wasn't getting the flower's pollen)
        public static double FLOWER_INTAKE_MS = 3000;
        public static double FLOWER_PUSH_MS = 1300;
        public static int CAPACITY = 4;              // balls the robot holds
    }

    public static class Gate {
        public static String SERVO_NAME = "gate";

        public static double CLOSED_POSITION = 0.07;
        public static double OPEN_POSITION = 0.4;
        public static double AUTO_SHOOT_MS = 2000; // how long Auto holds the gate open to empty the robot
        // Dec 12: one pulse per Auto shot wasn't enough to shake the balls loose: this many, the first as the gate
        // opens and each next one AUTO_PULSE_GAP_MS after the one before, all inside AUTO_SHOOT_MS
        public static int AUTO_PULSES = 2;
        public static double AUTO_PULSE_GAP_MS = 400;
        // Dec 12: the preload shot (Robot.shootPreloads) feeds in this long with the gate open before its first pulse:
        // the intake was off, and a pulse right as the gate opened pushed the preloads out the front. Added to
        // AUTO_SHOOT_MS for that shot
        public static double AUTO_PRELOAD_FEED_MS = 400;
    }

    /**
     * Bar across the front of the intake that swings down for matchloading (CAD "Intake": 1/8" Alm Matchloader Plate,
     * PLA Matchloader). A goBILDA torque servo on each side drives its plate through a short link; the plates pivot on
     * the front intake roller shaft, and the bar sits 6.25 in out from that shaft. The two sides are mirror images, so
     * one servo is reversed and both take the same positions. The CAD can't give the positions themselves (they depend
     * on which spline tooth each horn went on): set them with the Matchloader Tuner.
     */
    public static class Matchloader {
        public static String LEFT_SERVO_NAME = "matchloaderLeft";
        public static String RIGHT_SERVO_NAME = "matchloaderRight";
        public static boolean LEFT_REVERSED = false;
        public static boolean RIGHT_REVERSED = false; // mirrored
        // Each servo gets its own up / down position, because the horns' spline teeth never line up exactly and a
        // mismatch twists the bar and stalls both servos. TODO: fine-tune all four with the Matchloader Tuner
        // Right values = old shared position + the old RIGHT_TRIM of 0.33 (0.25 + 0.33, 0.6 + 0.33).
        public static double LEFT_UP_POSITION = 0.7;
        public static double LEFT_DOWN_POSITION = 0.05;
        public static double RIGHT_UP_POSITION = 0.05;
        public static double RIGHT_DOWN_POSITION = 0.75;
    }

    public static class Led {
        public static String SERVO_NAME = "led";
        public static double FLASH_MS = 300;
    }

    /** PsiKit logging of the robot's state for AdvantageScope (util/MatchLog). */
    public static class Logging {
        // Write an .rlog of every TeleOp and Auto run to the Control Hub (FIRST/data/logs). Off until TeleOp testing:
        // it costs loop time and nothing reads the logs yet. The sim logs the robot's state whatever this says.
        public static boolean ENABLED = true; // on for flywheel debugging (Nov 9)
    }

    /** Hive state from the Limelight 3A on the turret (HiveVision). */
    public static class Vision {
        public static String LIMELIGHT_NAME = "limelight";
        // AprilTag pipeline on the Limelight: family 36h11, tag size 82.55 mm, Full 3D on, LEDs off.
        public static int PIPELINE = 0;
        public static int POLL_RATE_HZ = 100;
        // Mount, landscape on the turret, 4.8 in ahead of its axis (CAD, Oct 26). Calibrate the tilt with the Hive Vision
        // Test OpMode
        public static double LENS_HEIGHT = 13;           // inches from the tiles to the lens
        public static double LENS_AHEAD = 4.8;             // inches from the turret axis to the lens, along the turret
        public static double TILT = Math.toRadians(40.3);    // above horizontal
        // Up-cell tags sit about 49.7 in above the tiles, down-cell tags about 35.5 in (at the 30° rest angle). Halfway,
        // about 42.5 in, barely moves with the rest angle, so keep the threshold near there. TODO: measure on the practice hive
        public static double HEIGHT_THRESHOLD = 42;        // inches
        public static int FRAMES_TO_SWITCH = 3;            // new frames in a row showing the other state
        public static long MAX_STALENESS_MS = 100;         // ignore results older than this
        public static int TURRET_HISTORY = 32;             // loops of turret angle kept, to know where it was for a frame
        // Dec 12: Auto reads the hive too (it used to only assume each volley tipped it, except Four / Three Cycle):
        // the camera corrects MatchState.hive, so the turret and the routines' choices go to the cell that's really up.
        // Auto's own flips (flipHive / setHive) get the manual holdoff below. False: Auto only assumes, as before
        public static boolean AUTO_HIVE_DETECTION = true;
        // Dec 12: at the flower-side launch spot (AutoRoutine.shootUpCellFromFlowerSide) Auto looks this long for the
        // LEFT cell's tags. A down cell's tags face away, so none in that time (when the camera has seen tags this
        // match) = the volley before didn't tip it, RIGHT is still up: it crosses to rightLaunch, shoots there, and
        // comes back, unless that's later than AUTO_CROSS_BACK_LATEST_S into Auto, when it parks at bottomPark instead
        public static double AUTO_HIVE_LOOK_MS = 1000;
        public static double AUTO_HIVE_FRESH_S = 0.5;      // tags seen this recently count as in view now
        public static double AUTO_CROSS_BACK_LATEST_S = 20;
        // After the operator sets the hive by hand, the camera needs this long of steady disagreement to overrule it
        public static double MANUAL_HOLDOFF_S = 2;
        public static double MANUAL_DISAGREE_S = 1;
        // Operator: hold square / circle this long to set that cell and lock (or unlock) automatic hive detection
        public static double HOLD_TO_LOCK_S = 1;
        public static int LOCK_RUMBLE_MS = 250;

        // Aim from the up cell's tags (core.AimCorrection): where the Limelight sees them against where the pose puts
        // them moves the aim target by the difference. The pose itself isn't changed. Off: aim from the pose alone
        public static boolean AIM_FROM_TAGS = false;
        public static double AIM_SMOOTHING = 0.3;         // share of each new frame's offset taken (1: latest frame only)
        public static double MAX_AIM_CORRECTION = 12;     // inches: a frame saying the pose is further off is a misread
        public static double AIM_HEIGHT_TOLERANCE = 6;    // inches: an up-cell tag further off in height = hive tipped
    }

    /**
     * Fusing odometry with the hive's AprilTags (core.PoseFilter, run by pedro.FusedLocalizer). The drifts and noises
     * are standard deviations; all PLACEHOLDERS until measured: drive a known square and watch the Pinpoint's error
     * grow, and log the Limelight's tag positions with the robot standing still.
     */
    public static class Localization {
        // Correct the pose from the hive's tags. Off: the pose is the Pinpoint's alone, as before.
        // Keep off: on the robot this Kalman fusion made localization less accurate, not more. Vision.AIM_FROM_TAGS
        // corrects only the aim from the tags instead
        public static boolean FUSE_HIVE_TAGS = false;
        // Odometry: how far off it gets
        public static double TRANSLATION_DRIFT = 0.1;                 // inches per √inch driven
        public static double HEADING_DRIFT_PER_RADIAN = 0.02;         // radians per √radian turned
        public static double HEADING_DRIFT_PER_S = Math.toRadians(0.5); // radians per √s: the IMU shaken by the drive
        // The hive's arm angle wanders this much while it settles on its shock absorbers
        public static double ARM_DRIFT_PER_S = Math.toRadians(2);     // radians per √s
        // How sure the filter is of a pose it's given (match start, corner reset) and of a hive's rest angle
        public static double START_POSITION_SIGMA = 1;                // inches
        public static double START_HEADING_SIGMA = Math.toRadians(1);
        public static double START_ARM_SIGMA = Math.toRadians(3);
        // A tag from the Limelight: its direction is good to about TAG_ANGLE_SIGMA, its distance to TAG_RANGE_FRACTION
        public static double TAG_ANGLE_SIGMA = Math.toRadians(0.5);
        public static double TAG_RANGE_FRACTION = 0.03;
        public static double TAG_POSITION_FLOOR = 0.25;               // inches, added to both
        // A tag further than this from where the filter expects it (squared Mahalanobis distance, 3 numbers: 16.3 is
        // 1 in 1000 by chance) is a misread or a moving hive, and is thrown out
        public static double GATE = 16.3;
        // Tags whose height puts their arm this far from the estimate mean the hive tipped: the arm starts over from them
        public static double ARM_JUMP = Math.toRadians(12);
        public static int ARM_JUMP_TAGS = 3; // ...from this many of its tags in a row
        // Loops kept to apply a late frame at the moment it was taken, and the oldest frame used (s)
        public static int HISTORY = 50;
        public static double MAX_AGE_S = 0.3;
    }

    // ARDUCAM DISABLED: the ball camera's constants (only the commented-out ball vision / pollen chase code used them)
//     /** Balls on the tiles from the goBILDA global shutter webcam by the intake (BallVision), and chasing pollen with it. */
//     public static class BallVision {
//         public static String WEBCAM_NAME = "webcam";
//         // The camera's MJPEG modes are 1280x800, 1280x720, 800x600 and 320x240; only 1280x800 is the whole sensor.
//         // Frames come in at CAPTURE size and are shrunk to FRAME size (same aspect) before the pipeline.
//         public static int CAPTURE_WIDTH = 1280;
//         public static int CAPTURE_HEIGHT = 800;
//         public static int FRAME_WIDTH = 640;
//         public static int FRAME_HEIGHT = 400;
//         // Manual exposure keeps motion blur down while driving; gain makes up the brightness.
//         // TODO: tune on the robot. 0 leaves the camera on auto exposure
//         public static double EXPOSURE_MS = 0;
//         public static int GAIN = 100;          // clamped to what the camera allows

//         // ---- Lens ----
//         // Nominal horizontal field of view, used when CAMERA_MATRIX is null
//         public static double HORIZONTAL_FOV = Math.toRadians(70);
//         // goBILDA's factory calibration for this camera (3122-0004-0001, USB 0C45:0366, teamwebcamcalibrations.xml,
//         // 1280x800 entry), scaled to FRAME_WIDTH x HEIGHT. A camera_calib.json from biobuzz_detection's
//         // calibrate_camera.py goes here the same way. null = uncalibrated: HORIZONTAL_FOV, and frames aren't undistorted
//         public static int CALIBRATION_WIDTH = 1280;
//         public static int CALIBRATION_HEIGHT = 800;
//         public static double[] CAMERA_MATRIX = {908.758, 908.758, 696.345, 376.979}; // fx, fy, cx, cy
//         public static double[] DISTORTION = {0.0374901, -0.0506747, 0, 0, -0.00229137}; // k1, k2, p1, p2, k3

//         // ---- Mount ----
//         // On the printed mount (Part 36) at the front of the intake's right side (CAD "02 - Intake", Oct 27). The camera
//         // is tilted 22° down, then turned 5° in toward the center line about the vertical, so it looks 5° left of
//         // straight ahead, 22° down, and isn't rolled. Lens position from the robot center (between the wheels, on the
//         // tiles), inches: the front of the lens in goBILDA's camera CAD, 1 mm behind the case's front face. Rows run
//         // along the case's long side (landscape), image up toward the top of the robot.
//         public static double LENS_FORWARD = 6.17;
//         public static double LENS_LEFT = -4.96;
//         public static double LENS_HEIGHT = 8.93;
//         public static double YAW = Math.toRadians(5);   // + = turned left
//         public static double TILT = Math.toRadians(22); // below horizontal
//         public static double ROLL = 0;                  // + = the right side of the image is higher

//         // ---- Pipeline ---- (BallPipeline; the rest of its settings are in BallPipeline.Settings)
//         // Same values as biobuzz_detection's ball_pipeline.py: change them there first and check with its evaluate.py.
//         // Hue windows, OpenCV H (0-179). Deliberately broad; the field-contrast check is what rejects the field.
//         public static int[][] POLLEN_HUE = {{12, 45}};
//         public static int[][] RED_NECTAR_HUE = {{0, 10}, {165, 179}}; // red wraps around 0
//         public static int[][] BLUE_NECTAR_HUE = {{88, 132}};
//         // A ball pixel's saturation has to be this many times the frame's median (the field's), clamped
//         public static double FIELD_CONTRAST_K = 4.5;
//         public static double FIELD_CONTRAST_MIN = 75;
//         public static double FIELD_CONTRAST_MAX = 130;
//         // Size gate: x the pixel diameter a ball should have where it is (from the mount above)
//         public static double SIZE_MARGIN_LO = 0.55;
//         public static double SIZE_MARGIN_HI = 1.60;
//         // Circle test, on the convex hull
//         public static double MIN_CIRCULARITY = 0.65;
//         public static double MIN_CIRCLE_FILL = 0.60;
//         // Recovering a ball merged with tape: share of directions its edge has to be round in, and how round
//         public static double MIN_ROUND_FRAC = 0.75;
//         public static double ROUND_TOL = 0.05;
//         // Straight-line rejection is among the slowest stages; off still rejects most straight clutter
//         public static boolean LINE_FILTER = true;

//         // ---- Intake ---- (CAD)
//         public static double INTAKE_REACH = 7;      // inches from the robot center forward to the intake's mouth
//         public static double INTAKE_WIDTH = 10.1;   // inches between the intake's side plates, centered on the robot

//         // ---- Target ----
//         public static double LOCK_GATE = 6;         // inches: a pollen this close to the target's last spot is the target
//         public static double LOCK_GATE_FRACTION = 0.2; // ...or this fraction of its distance, if more (far estimates are noisier)
//         public static double SMOOTHING = 0.5;       // weight of each new sighting in the target's position
//         // Which pollen to go for: distance plus TURN_COST inches per radian the intake has to turn to face it (90° = 19 in)
//         public static double TURN_COST = 12;
//         public static double SWITCH_MARGIN = 0.6;   // another pollen takes over when it costs under this x the target's cost
//         public static int SWITCH_FRAMES = 6;        // ...for this many frames in a row
//         // The camera can't see the last few inches before the mouth (with the CAD mount, 2-5 in). A target last seen
//         // within NEAR_MOUTH of the mouth, in front of it and touching the edge of the frame (within EDGE_MARGIN_PX),
//         // went into that blind spot rather than getting lost.
//         public static double NEAR_MOUTH = 12;
//         public static double EDGE_MARGIN_PX = 12;

//         // ---- Chase ----
//         // in/s (the drive tops out near 90). Was 30 / 22 near a ball; the path slows to its end at the ball anyway
//         public static double CHASE_MAX_SPEED = 50;
//         public static double NEAR_BALL_SPEED = 50;     // in/s within NEAR_BALL_DISTANCE of the ball: lower it if the intake knocks balls away
//         // Slow near a hive foot or flower column: on the stretch of a path where the robot's center comes within
//         // OBSTACLE_SLOW_DISTANCE of one (from its outside), starting OBSTACLE_BRAKE_LEAD inches before, to slow down in
//         public static double OBSTACLE_SPEED = 22;      // in/s
//         public static double OBSTACLE_SLOW_DISTANCE = 14; // inches: the robot's half length plus 6
//         public static double OBSTACLE_BRAKE_LEAD = 12;    // inches
//         public static double NEAR_BALL_DISTANCE = 24;  // inches, robot center to ball
//         public static double OVERSHOOT = 4;         // inches the mouth drives past the ball
//         public static double REPLAN_DISTANCE = 2;   // inches the target has to move before the path is redone
//         public static double REPLAN_FRACTION = 0.1; // ...or this fraction of the distance to it, if more (far estimates wobble)
//         public static double LOST_S = 0.5;          // a target out of view this long (not at the intake) is given up
//         public static double CONFIRM_S = 0.4;       // after driving over it, how long it has to stay gone to count
//         // With no pollen to chase the robot turns in place to look for more: left, the way the camera already looks
//         // rad/s. At 6 ms exposure a frame smears about 1° (under a pollen's width at 40 in), and a ball stays in the
//         // 70° view about 10 frames at 25 a second. TODO: tune on the robot, slower if frames blur
//         public static double SEARCH_TURN_RATE = Math.toRadians(180);
//         public static double SEARCH_TURN = Math.toRadians(360);     // turned this far without seeing pollen, the chase ends
//         // A search turns from a spot with room to turn (the robot's half diagonal plus KEEP_OUT_MARGIN clear of the
//         // walls, the hive's feet and the flowers), driving there first, for up to SEARCH_MOVE_S
//         public static double SEARCH_MOVE_S = 3;
//         // Giving up on a target, skipping it (and any pollen within SKIP_RADIUS of it) for SKIP_S: when the robot gets
//         // no closer for STUCK_S (moved under STUCK_DISTANCE and turned under STUCK_TURN), as against a wall, or when it
//         // has been within IN_REACH of the robot's center (the mouth's reach plus a bit) for IN_REACH_S without going in
//         public static double STUCK_S = 0.75;
//         public static double STUCK_DISTANCE = 1;
//         public static double STUCK_TURN = Math.toRadians(5);
//         public static double IN_REACH = 10;
//         public static double IN_REACH_S = 1.5;
//         public static double SKIP_RADIUS = 4;
//         public static double SKIP_S = 6;
//         // A target rolling faster than this (net, over MOVING_WINDOW_S) is waited for, not chased
//         public static double MOVING_SPEED = 10;     // in/s
//         public static double MOVING_WINDOW_S = 0.3;
//         // Turning faster than this, ball positions smear (the pose and the frame aren't from quite the same moment), so
//         // a still ball looks like it's rolling: it isn't judged then
//         public static double ROLLING_MAX_TURN = Math.toRadians(45); // rad/s
//         // How many to have before going to shoot: with MIN_LOAD picked up and no more pollen within NEARBY_DISTANCE of
//         // the robot, the chase ends (Chase And Shoot); with pollen that close it keeps going, up to the capacity
//         public static int MIN_LOAD = 2;
//         public static double NEARBY_DISTANCE = 36;  // inches, robot center to ball
//         // A ball within LINE_UP_DISTANCE of a wall, a hive foot or a flower column is approached square from its open
//         // side: first to LINE_UP_OUT out on that line (unless already within LINE_UP_TOLERANCE of it), then nose in
//         public static double LINE_UP_DISTANCE = 10;
//         public static double LINE_UP_OUT = 14;
//         public static double LINE_UP_TOLERANCE = 3;
//     }

    public static class Launcher {
        public static String FLYWHEEL_MOTOR_NAME = "flywheel";
        public static DcMotorSimple.Direction FLYWHEEL_DIRECTION = DcMotorSimple.Direction.FORWARD;

        // ---- Flywheel ----
        // goBILDA 6000 RPM: 28 ticks/rev, about 2800 ticks/sec flat out. The counter-rollers are geared off this motor.
        public static double FLYWHEEL_MAX_VELOCITY = 1628; // ticks/sec (Dec 9)
        // Highest speed the flywheel is sent to while aiming at the hive (ticks/sec): we never score from anywhere that
        // needs more, and spinning up past it only costs time. A shot that needs more counts as no shot, and the
        // flywheel holds the last speed it had for one within the cap. The tuners and the Shot Table Calibration's
        // hand-set speed aren't capped
        public static double FLYWHEEL_SPEED_CAP = 1100;
        // What it holds out of range before there's been a shot within the cap (ticks/sec): a typical shot's speed
        public static double FLYWHEEL_OUT_OF_RANGE_VELOCITY = 830;
        // Fixed speed for spinUp() and the Flywheel Tuner
        public static double TARGET_VELOCITY = 1609;  // ticks/sec (Oct 26)
        public static double VELOCITY_TOLERANCE = 50; // ticks/sec, when not aiming with ShotSolver. TODO: tune
        public static double VELOCITY_NUDGE = 25;     // ticks/sec per operator press. TODO: tune
        public static double VELOCITY_NUDGE_BIG = 100; // ticks/sec per operator bumper press (TeleOp gamepad 2 RB / LB)
        // Unjam (TeleOp gamepad 2 hold cross): open-loop flywheel power, reversed and gentle, so a stuck ball is backed
        // out of the flywheel rather than flung. The speed controller is bypassed while it's held. Negative = reverse
        public static double UNJAM_FLYWHEEL_POWER = -0.3;
        /** How the flywheel holds its speed. All run in our own loop (subsystems.FlywheelController), not the hub's. */
        public enum FlywheelControl {
            PIDF,        // battery-compensated feedforward plus PID on the speed error
            BANG_BANG,   // full power below target, the feedforward at or above it
            HYBRID,      // full power while more than FLYWHEEL_FULL_POWER_ERROR below target, PIDF closer in
            ASYMMETRIC_P // battery-compensated feedforward + steeper kP below target, softer kP above (smooth clip)
        }
        // Dec 10: battery-compensated asymmetric P + FF with the low-lag velocity observer (replaces HYBRID + lagged
        // getVelocity() to recover quickly after each ball without overshoot).
        public static FlywheelControl FLYWHEEL_CONTROL = FlywheelControl.ASYMMETRIC_P;
        // HYBRID: ticks/sec below target where full power hands over to PIDF.
        public static double FLYWHEEL_FULL_POWER_ERROR = 40;
        // Feedforward: power at 12 V to hold a speed, scaled by 12 / battery volts so it holds the same on a tired battery.
        // The Flywheel Auto Tuner prints KV. A little low is fine; too high and the flywheel settles above target.
        public static double FLYWHEEL_KV = 0.000641; // power per tick/sec (Dec 9)
        public static double FLYWHEEL_KS = 0.003244;        // power to overcome friction
        // PID on the speed error (PIDF / HYBRID modes).
        public static double FLYWHEEL_KP = 0.003845; // power per tick/sec of error (Dec 9)
        public static double FLYWHEEL_KI = 0;        // power per tick of accumulated error
        public static double FLYWHEEL_KD = 0;        // power per tick/sec²; leave 0: the speed reading is too noisy to differentiate
        // ASYMMETRIC_P (Dec 10): 12V-referenced proportional gains below vs above target, scaled by 12 / volts
        // along with feedforward so recovery stiffness stays constant as the battery sags and clips smoothly to 1.0.
        public static double FLYWHEEL_KP_BELOW = 0.008; // power (at 12 V) per tick/sec below target
        public static double FLYWHEEL_KP_ABOVE = 0.003; // power (at 12 V) per tick/sec above target
        // Low-lag velocity observer (Dec 10, subsystems.FlywheelVelocityObserver): estimates speed from encoder ticks
        // and the motor's voltage model instead of the REV Hub's lagged getVelocity().
        public static double FLYWHEEL_TIME_CONSTANT = 0.4;       // s: driven spin-up time constant (TODO: fit to logs)
        public static double FLYWHEEL_COAST_TIME_CONSTANT = 1.5; // s: unpowered FLOAT coast-down time constant
        public static double FLYWHEEL_OBSERVER_BANDWIDTH = 35.0; // rad/s: higher tracks ball drops faster, lower filters 28-CPR noise more

        // ---- Turret ----
        // Angles are robot-relative radians: 0 = facing the front of the robot, positive = counter-clockwise.
        // Two Axon MINI+ servos in continuous rotation (CR) mode turn the 90T ring (CAD "Turret", Dec 3): each servo
        // has a 60T MOD 0.8 gear on a shared 20T pinion, and a 30T helical on the pinion's shaft drives the 90T ring.
        // 60/20 × 30/90 = 1: one servo turn is one turret turn. Both sit spline-up on the same mount and mesh the same
        // pinion, so the same power turns them the same way: same direction (confirmed by the team, Dec 3). Keep the
        // two equal. If + power turns the turret clockwise (it must turn CCW), flip BOTH together; set
        // TURRET_ENCODER_REVERSED separately so the angle goes up CCW.
        /** How the two turret Axons are driven. */
        public enum TurretMode {
            CR_PID,  // Axons programmed in continuous rotation mode; our PID on the analog encoder (TURRET_KP...)
            POSITION // Axons programmed in servo mode; each is sent the target angle as a position, and its own loop holds it
        }
        // Dec 11: POSITION. In CR mode the turret either stalled 20-35° short of target (kS 0) or wiggled around it
        // (auto-tuned kS), with friction that grows with turret angle (TeleOp logs, Dec 11). The gearing is 1:1, so the
        // 315° of travel fits inside the Axon's programmable range (up to 355°). Read once, when the Launcher is built.
        public static TurretMode TURRET_MODE = TurretMode.POSITION;
        // ---- POSITION mode ----
        // Program BOTH Axons the same (Axon programmer: servo mode, the same range and center, e.g. 355°), or they fight
        // each other through the shared pinion (buzzing, heat). The Driver Station config can stay ContinuousRotationServo:
        // the Launcher drives the same ports as positional servos.
        // Servo position (0..1) with the turret facing straight forward, and turret degrees per 1.0 of servo position
        // (negative if a higher position turns it clockwise). Measure both with the Turret Tuner's calibration
        // (triangle). Starting guess: a 355° range centered on the middle of travel (-22.5°): 0.5 + 22.5 / 355.
        // TODO: calibrate on the robot
        public static double TURRET_SERVO_ZERO_POSITION = 0.4950;
        public static double TURRET_SERVO_DEG_PER_UNIT = 337.6;
        // Added to the right servo's position only, to stop the two fighting if their programming doesn't quite match:
        // with the turret holding, nudge it until neither servo buzzes or warms up
        public static double TURRET_RIGHT_SERVO_TRIM = 0;
        // false: only the left servo is driven; the right one gets no signal and goes limp (if the two still fight)
        public static boolean TURRET_RIGHT_SERVO_ENABLED = true;
        // Pulse widths for servo positions 0 and 1. The SDK's default is 600-2400 µs; Axons use 500-2500 µs for their
        // full programmed range. TODO: check against the Axon programmer's settings
        public static double TURRET_SERVO_PWM_LOW_US = 500;
        public static double TURRET_SERVO_PWM_HIGH_US = 2500;
        // Aim this far ahead along the target's motion, for the servo's lag while tracking (seconds). 0: off. TODO: tune
        public static double TURRET_SERVO_LEAD_S = 0;
        // Don't resend a position that moved less than this: servo writes are separate hub commands (loop time)
        public static double TURRET_SERVO_RESEND_DEG = 0.2;
        // ---- Both modes ----
        public static String TURRET_LEFT_SERVO_NAME = "turretLeft";
        public static String TURRET_RIGHT_SERVO_NAME = "turretRight";
        public static DcMotorSimple.Direction TURRET_LEFT_DIRECTION = DcMotorSimple.Direction.FORWARD;
        public static DcMotorSimple.Direction TURRET_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
        // Melonbotics analog absolute encoder on a second 30T meshing the ring, in a hub analog port. It turns
        // TURRET_ENCODER_RATIO times per turret turn, so the Launcher counts its wraps (core.TurretEncoder). It's
        // absolute within one wrap (120° of turret): at INIT the turret has to be within ±60° of forward (or of where
        // Auto left it) for the right wrap to be picked. No more zeroing by hand.
        public static String TURRET_ENCODER_NAME = "turretEncoder";
        public static double TURRET_ENCODER_RATIO = 90.0 / 30.0; // encoder turns per turret turn (CAD)
        public static double TURRET_ENCODER_MAX_VOLTAGE = 3.3;   // volts at a full turn. TODO: check (Turret Tuner shows min / max)
        // Turning the turret CCW must make the angle go up: flip this if the Turret Tuner shows it going down
        public static boolean TURRET_ENCODER_REVERSED = false;   // TODO: check on the robot
        // The encoder's reading (degrees, 0-360) with the turret facing straight forward. Face it forward and read
        // "Encoder raw (deg)" in the Turret Tuner. TODO: set on the robot
        public static double TURRET_ENCODER_ZERO = 1.5272727;
        // Soft limits: from straight forward (the Limelight facing the intake's front bar) the turret can turn this far
        // right (clockwise, negative) and left (counter-clockwise, positive). Targets between them, behind the robot,
        // park on the nearer limit (TurretLimits). Hard stops are at -180° / +135°.
        // Dec 11: pulled in from -180° / +135° (no margin): 10° inside the right stop, 15° inside the left. Right is only
        // 10° so Four Cycle Garden Flowers Park's rear-flower shot (-166.5° to the LEFT cell) stays reachable (the team
        // chose this over re-pathing that Auto). In POSITION mode the servo mapping
        // (TURRET_SERVO_ZERO_POSITION / DEG_PER_UNIT) is a few degrees off at the ends of travel, so commanding the stop
        // drove the turret into it: the Axon stalls, stops responding and overheats its wire. Don't move these back
        // toward the stops without checking the encoder reading at the limit (Turret Tuner) stays clear of them.
        public static double TURRET_MIN_ANGLE = Math.toRadians(-167); // right; hard stop -180°
        public static double TURRET_MAX_ANGLE = Math.toRadians(135);  // left; hard stop +135°
        // POSITION mode: neither turret servo is sent a position outside these (0..1), the right one's trim included.
        // They narrow the angle limits above to what the servos can reach (Launcher.getTurretMinAngle / MaxAngle).
        // Low positions are the right (-180°) side. Dec 11: 0.2 floor on that side; with ZERO 0.495 and 337.6°/unit
        // that is about -99.6°, tighter than TURRET_MIN_ANGLE. The left side is unlimited (1.0)
        public static double TURRET_SERVO_MIN_POSITION = 0.2;
        public static double TURRET_SERVO_MAX_POSITION = 1.0;
        // Turret pivot relative to the robot center (inches, +x forward, +y left): the ring gear's axis (CAD, Oct 26;
        // still centered in the Dec 3 CAD)
        public static double TURRET_OFFSET_X = 0;
        public static double TURRET_OFFSET_Y = 0;
        // ---- CR_PID mode only (TURRET_KP .. TURRET_MAX_POWER, TURRET_KV); unused in POSITION mode ----
        // Starting points for the CR servos, NOT tuned: the old values were for the geared motor, about 4x faster.
        // Run the Turret Auto Tuner, then check in the Turret Tuner. TODO: tune
        public static double TURRET_KP = 0.2;         // power per radian of error
        public static double TURRET_KI = 0;           // power per radian-second
        public static double TURRET_KD = 0.005;        // power per radian/sec of speed error
        // Static friction: added toward the target, so small errors still move the turret. CR servos have a small
        // deadband around 0 power, so this matters more than it did with the motor. TODO: from the Turret Auto Tuner
        public static double TURRET_KS = 0;
        public static double TURRET_KS_DEADBAND = Math.toRadians(0.5); // no kS this close, so it doesn't buzz on target
        public static double TURRET_MAX_POWER = 1.0;
        public static double TURRET_ANGLE_TOLERANCE = Math.toRadians(1); // when not aiming with ShotSolver
        public static double TURRET_NUDGE = Math.toRadians(1); // per operator press
        public static double HOOD_NUDGE = Math.toRadians(1);   // launch angle per operator press (TeleOp gamepad 2 RT / LT)

        // ---- Tracking ----
        // Velocity feedforward, so the turret keeps up while the robot drives and turns instead of lagging behind.
        // Power per radian/sec of turret speed. 1 / free speed is a good start: an Axon MINI+ at 1:1 in CR mode does
        // roughly 90 RPM ≈ 9.5 rad/s. TODO: measure (full power in the Turret Tuner, read the speed)
        public static double TURRET_KV = 1.0 / 9.5;
        // Aim from where the robot will be this far ahead, to make up for loop, localizer lag, and transfer time (seconds). TODO: tune
        public static double AIM_LOOKAHEAD = 0.2;

        // ---- Hood ----
        // An Axon servo in the launcher turns the moving hood (it carries the three 1 in counter-rollers) around the
        // flywheel axle (CAD "Launcher", Dec 3). The servo's shaft has a 26T helical each side, meshing a gear sector on
        // each moving hood: sector pitch radius ≈ 5.17 in (≈175T), so the servo turns ≈6.7° per hood degree. The hood is
        // concentric with the flywheel, so the launch angle moves 1:1 with it. "Hood angle" everywhere is the launch
        // angle above horizontal. In the Dec 3 CAD the hood lip is at 137° around the axle: a 47° launch.
        public static String HOOD_SERVO_NAME = "hood";
        // Re-solve the hood every loop from the flywheel's MEASURED speed and the robot's motion (it makes up for the
        // flywheel dropping after a ball, and for driving toward / away from the hive). Off: the hood holds the
        // planned angle for the distance and the flywheel's speed has to be right, as with the old fixed hood
        public static boolean HOOD_COMPENSATION = true;
        // The hood's range: servo positions just inside the hard stops, set with the Hood Tuner (square saves MIN,
        // circle saves MAX), and the launch angles at those stops, from the design (not measured). Angles in between
        // are spread evenly between the two positions (Launcher.hoodPosition).
        // Starting positions: 0 is the servo's zero, just inside the low stop; 0.465 is 40° by the 6.7:1 gearing.
        // TODO: set the positions on the robot with the Hood Tuner before running TeleOp
        // Dec 10: 15° and 35° were measured from vertical, so launch angles above horizontal are 55° (flatter, pos 0.21)
        // to 75° (steeper, pos 0.72).
        public static double HOOD_MIN_POSITION = 0.21;
        public static double HOOD_MAX_POSITION = 0.72;
        public static double HOOD_MIN_ANGLE = Math.toRadians(55);
        public static double HOOD_MAX_ANGLE = Math.toRadians(75);
        // How fast the hood turns (rad/s of hood): about the Axon's ~550°/s through the 6.7:1 gearing. The code can't see
        // the servo's position, so it estimates it from this to know when the hood has got there. TODO: measure
        public static double HOOD_SPEED = Math.toRadians(142.85714);
        public static double HOOD_ANGLE_TOLERANCE = Math.toRadians(1); // when not aiming with ShotSolver
        // Where the ball leaves, from the CAD: the ball's center rides on a circle of BALL_PATH_RADIUS around the
        // flywheel axle (between the 72 mm wheel and the hood), and leaves where the hood ends. The axle is
        // HOOD_AXLE_AHEAD in front of the turret axis (along the shot) and HOOD_AXLE_HEIGHT above the tiles
        public static double HOOD_AXLE_AHEAD = 2.34;
        public static double HOOD_AXLE_HEIGHT = 9.75;
        public static double BALL_PATH_RADIUS = 2.45;
        // The hood angle the flywheel's speed is planned for: steep close in, flatter far out, a straight line between
        // these two points (clamped to the range). From the shot model: a standing shot only goes in above a minimum
        // launch angle (about 55° at 36 in, 45° at 60 in, 35° at 84 in, under 30° past 100 in), and a few degrees above
        // it is the most forgiving. With HOOD_COMPENSATION the hood then moves off this angle as the shot needs.
        public static double HOOD_PLAN_NEAR_DISTANCE = 36;  // inches, turret to the opening
        public static double HOOD_PLAN_NEAR_ANGLE = Math.toRadians(60);
        public static double HOOD_PLAN_FAR_DISTANCE = 120;
        public static double HOOD_PLAN_FAR_ANGLE = Math.toRadians(32);
        // Closer than HOOD_PLAN_NEAR_DISTANCE and no shot at the planned angle: try this much steeper, a few times
        public static double HOOD_PLAN_STEP = Math.toRadians(5);

        // ---- Shot model (ShotSolver) ----
        // Every shot is simulated (gravity, drag, and lift if the ball spins) to find the exit speed, hood angle and
        // turret angle that put the ball through the middle of the opening, allowing for the robot's motion.
        // Flywheel ticks/sec per inch/sec of ball exit speed. Depends on wheel size and grip, so it has to be measured:
        // stand still, nudge the flywheel until shots go through the middle of the opening, and read "Calibration" in
        // the TeleOp details. Average it over a few distances. Starting estimate: the 72 mm Rhino wheel at 1:1 on the
        // 28-tick motor, the ball leaving at 80% of rim speed (counter-rollers: both surfaces move, so the full rim
        // speed, not the half a single wheel on a fixed hood gives): 28 / (π × 2.835 in × 0.8) ≈ 3.9 (Oct 29).
        // Grip 0.7 to 0.9 makes it 4.5 to 3.5.
        // Measured on the old fixed-hood launcher: the Dec 3 launcher pinches the ball between the 60 / 72 mm wheels
        // and the counter-rollers on the moving hood, so re-measure it (Shot Calibration). TODO: re-measure
        public static double FLYWHEEL_TICKS_PER_EXIT_SPEED = 3.4;
        // The ball keeps the robot's velocity when it leaves; false simulates every shot from a standstill
        public static boolean SHOOT_ON_THE_MOVE = true;
        // Fastest robot speed (in/s) the flywheel's speed allows for. Driving faster, it's set as if the robot were
        // moving this fast, so a fast drive in to stop and shoot doesn't spin it way up (it can't brake, only coast
        // down). The turret still leads the full speed. 0: the flywheel always plans a standing shot
        public static double FLYWHEEL_MOVE_LIMIT = 0;
        // Pollen, from the AndyMark product page. Nectar is bigger and heavier in proportion, so it flies the same.
        public static double BALL_DIAMETER = 2.8; // inches
        public static double BALL_MASS = 0.0249;  // kg
        // Air: drag 0.4-0.6 for a smooth sphere. TODO: fit to real shots
        public static double DRAG_COEFFICIENT = 0.5;
        // No lift: the counter-rollers send the ball out with essentially no spin (Oct 28). A launcher that left
        // backspin on it would give lift of about 0-0.45
        public static double LIFT_COEFFICIENT = 0;
        public static double AIR_DENSITY = 1.2;   // kg/m³
        public static double SCORING_MARGIN = 0.5; // inches the ball's edge must clear each side of the opening by
        // Ready to shoot once flywheel and turret errors are within this fraction of what the shot can take
        public static double READY_WINDOW_FRACTION = 0.5;

        // ---- Shot table (core.ShotTable) ----
        // Flywheel speed from measured spots instead of the shot model: the model's speeds were inconsistent (Nov 10).
        // The turret still aims with the model (it leads the target on the move). Fill the table with the Shot Table
        // Calibration OpMode; it lives in /sdcard/FIRST/data/shot_table.csv on the robot. The repo's copy,
        // TeamCode/src/main/assets/shot_table.csv, is used when the robot has no file of its own.
        // With the table empty (or this false) the flywheel goes back to the model.
        // Off Nov 14: the model sets the flywheel speed. On Dec 11: the model's hood was far off, so the table now
        // records the hood too, and sets both (entries with a hood; until there are any, the hood is the model's)
        public static boolean USE_SHOT_TABLE = true;
        // Dec 12: MANUAL shot, toggled in TeleOp with gamepad 2 triangle (starts in shot table mode each OpMode): every
        // shot at this one flywheel speed and hood, nothing from the shot table or the model. The turret still aims at
        // the hive. The operator's speed / hood nudges still add on top (they start at 0).
        public static double MANUAL_FLYWHEEL_SPEED = 1100; // ticks/sec
        // Hood in the team's scale, from vertical: 15° (min, servo 0.72) to 35° (max, servo 0.21). 22° from vertical =
        // a 68° launch angle (the code's scale, 90° minus it) = servo 0.542
        public static double MANUAL_HOOD_FROM_VERTICAL_DEG = 22;
        // Dec 12: Auto uses a manual shot too, preset per launch zone (by which half of the field the robot is in, our
        // side's coordinates): CLOSE = the audience half (startLaunch, rightLaunch: RIGHT cell), FAR = the rear half
        // (flowerLaunchHeading: LEFT cell). While true, AUTO_FIXED_HOOD, AUTO_HOOD_OFFSET_DEG and AUTO_FLYWHEEL_SPEED
        // aren't used (AUTO_TURRET_OFFSET_DEG still is). False: Auto as before
        public static boolean AUTO_MANUAL_SHOT = true;
        // Hoods from vertical like MANUAL_HOOD_FROM_VERTICAL_DEG: 20.5° = a 69.5° launch angle (servo 0.580)
        public static double AUTO_CLOSE_FLYWHEEL_SPEED = 1140;
        public static double AUTO_CLOSE_HOOD_FROM_VERTICAL_DEG = 20.5;
        public static double AUTO_FAR_FLYWHEEL_SPEED = 1090;
        public static double AUTO_FAR_HOOD_FROM_VERTICAL_DEG = 20.5;
        // Red-side y dividing the zones: the field's middle (the hive's center)
        public static double AUTO_FAR_ZONE_Y = 72;
        // Dec 11: true = the speed and hood of the calibrated spot nearest this distance, as saved (no in-between
        // values): the interpolated / extrapolated ones were off. False = a straight line between the spots either side
        public static boolean SHOT_TABLE_NEAREST = true;
        // How far past the nearest / farthest entry (inches) the table still extrapolates and calls it a shot
        public static double SHOT_TABLE_EXTRAPOLATE = 12;
        // Entries within this many inches of each other are averaged into one point before interpolating, so repeat
        // saves at about the same distance smooth out noise rather than zig-zag. 0 interpolates through every entry
        public static double SHOT_TABLE_MERGE = 3;
        // Flywheel at-speed window with the table when the model has no margin for this shot (ticks/sec either way)
        public static double SHOT_TABLE_TOLERANCE = 40;

        // Dec 12: Auto's shots went in too high: its hood starts this many degrees off the shot table's (or model's)
        // angle, for every shot, like the TeleOp operator's hood nudge (- flatter / lower, + steeper; 1 TeleOp RT/LT
        // press = 1°). Read when Auto starts. -3 was still too high (preloads). Back to 0 once the table has entries
        // saved at Auto's own launch spots
        public static double AUTO_HOOD_OFFSET_DEG = -9;
        // Dec 12: with AUTO_FIXED_HOOD every Auto shot holds the hood at AUTO_HOOD_FROM_VERTICAL_DEG and
        // AUTO_HOOD_OFFSET_DEG isn't used. False: the table / model's hood plus the offset.
        // Careful, two scales: the team measures the HOOD from vertical, 15° (min, servo 0.72) to 35° (max, servo 0.21);
        // the code's HOOD_MIN / MAX_ANGLE are the LAUNCH angle above horizontal, 90° minus that: 75° to 55°. So the
        // team's min is the code's max. 18° from vertical = a 72° launch (servo 0.644)
        public static boolean AUTO_FIXED_HOOD = true;
        public static double AUTO_HOOD_FROM_VERTICAL_DEG = 19;
        // Fixed Auto flywheel speed (ticks/sec). 0 = from the shot table / model as now (Dec 12: that speed is good)
        public static double AUTO_FLYWHEEL_SPEED = 0;
        // Dec 12: Auto's turret aimed too far right: it starts this many degrees off the aim, like the TeleOp operator's
        // turret nudge (+ left / counter-clockwise, - right; 1 TeleOp press = TURRET_NUDGE, 1°). Read when Auto starts
        public static double AUTO_TURRET_OFFSET_DEG = 0; // Start/close launch: 1140, 69.5deg; far launch: 1090,69.5
    }

    /** Red-side poses in Pedro coordinates (inches). Blue is rotated 180° with Alliance.apply; never write blue poses. */
    public static class Field {
        // Center of each cell's opening, from the red driver station's point of view, with the heading pointing out of
        // the opening. The hive is 15.75 in from field center toward our wall, and the up cell's
        // opening is centered 15.7 in out from the hive center. Checked Oct 28 at 12.75 in; moved 3 in toward the
        // alliance wall Nov 13 (aim was off, the field geometry may not match), with HiveTags.PIVOT_FROM_CENTER
        public static Pose RED_HIVE_LEFT_CELL = new Pose(56.25, 87.7, Math.toRadians(90));   // rear cell
        public static Pose RED_HIVE_RIGHT_CELL = new Pose(56.25, 56.3, Math.toRadians(-90)); // audience cell
        // The up cell's opening (Competition Manual 9.6): 20 in wide, 14 in tall, centered 59.6 in
        // above the tiles, and leaning back 30° with the arm, so its face points outward and 30° up
        public static double HIVE_OPENING_CENTER_Z = 59.6;
        public static double HIVE_OPENING_WIDTH = 20;
        public static double HIVE_OPENING_HEIGHT = 14;
        public static double HIVE_OPENING_TILT = Math.toRadians(30);

        // The walls' inside faces are WALL in from Pedro's 0 and 144: the field is 141.5 in across inside them, and
        // centered on 72 like everything measured from the middle (the hive, its tags, the tile seams). The tiles next
        // to the walls are the ones cut short
        public static double WALL = (144 - 141.5) / 2;

        // Flower column centers, one on each perimeter wall on a tile seam (Competition Manual 9.4), about 3.5 in off
        // the wall. The set looks the same from both alliances, so it's used as is for blue.
        public static Pose[] FLOWERS = {
                new Pose(48, 144 - WALL - 3.5),  // rear wall
                new Pose(96, WALL + 3.5),        // audience wall
                new Pose(WALL + 3.5, 48),        // red alliance wall
                new Pose(144 - WALL - 3.5, 96),  // blue alliance wall
        };

        // Where the pollen chase won't go for a ball. Both are symmetric about the field center, so they're the same
        // for blue. The hive's frame stands on two foot bars, 2 in wide and 41 in long, 49.5 in apart across the
        // hive; robots drive between them. TODO: check against the real field
        public static double[][] HIVE_FEET = {     // x0, y0, x1, y1
                {46.27, 51.5, 48.27, 92.5},
                {95.73, 51.5, 97.73, 92.5},
        };
        public static double FLOWER_RADIUS = 2.65;   // a flower column's outside. TODO: check against the real field
        public static double FLOWER_KEEP_OUT = 5;  // inches from a flower column's center: inside it, or only the bottom one can be taken
        public static double KEEP_OUT_MARGIN = 2;  // inches added around the hive's feet
        // In AUTO each alliance has its side of the field, columns A to C for red (x < CENTER_LINE), D to F for blue;
        // driving onto the other side may be STRATEGIC (G402). A chase kept to our side stays HALF_MARGIN short of it
        // (the pose estimate's error and the drive's overshoot); its drives pass our hive foot on the far side
        public static double CENTER_LINE = 72;
        public static double HALF_MARGIN = 2;

        // Robot frame, inches: width side to side, length front to back (measured Dec 10; older CAD comments elsewhere may be stale).
        public static double ROBOT_WIDTH = 16.9; // Dec 10
        public static double ROBOT_LENGTH = 16.5; // Dec 10

        // Pose resets: robot pushed into the corner, back against the alliance wall, so the center is half the
        // length off the alliance wall and half the width off the side wall.
        // START_X/Y_OFFSET: measured correction, inches, in red-side coordinates (Alliance.apply mirrors it for blue).
        // With START_X_OFFSET = 1, a robot placed at the real 72, 72 read 74.6, 70.7 on telemetry, so x moves
        // 2.6 in down (1 - 2.6 = -1.6) and y 1.3 in up.
        public static double START_X_OFFSET = -1.6;
        public static double START_Y_OFFSET = 1.3;
        // The right corner needs its own correction: starting there with the offsets above, a robot placed at the
        // real 72, 72 read 75.4, 70.7, so x moves another 3.4 in down (-1.6 - 3.4 = -5.0) and y another 1.3 up
        // (1.3 + 1.3 = 2.6).
        public static double RIGHT_START_X_OFFSET = -5.0;
        public static double RIGHT_START_Y_OFFSET = 2.6;
        public static Pose RED_LEFT_CORNER =  // tile A6, alliance wall x rear wall
                new Pose(WALL + ROBOT_LENGTH / 2 + START_X_OFFSET, 144 - WALL - ROBOT_WIDTH / 2 + START_Y_OFFSET, 0);
        public static Pose RED_RIGHT_CORNER = // tile A1, alliance wall x audience wall
                new Pose(WALL + ROBOT_LENGTH / 2 + RIGHT_START_X_OFFSET, WALL + ROBOT_WIDTH / 2 + RIGHT_START_Y_OFFSET, 0);
    }
}
