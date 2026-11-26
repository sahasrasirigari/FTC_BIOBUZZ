package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.Arrays;
import java.util.List;

@TeleOp(name = "LimelightV1TeleOp", group = "Competition")
public class LimelightV1TeleOp extends LinearOpMode {

    // =====================================================================
    // HARDWARE
    // =====================================================================

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    private DcMotor intake;
    private DcMotor booster;
    private DcMotorEx flywheel;

    private DcMotorEx turret;

    private IMU imu;

    private Limelight3A limelight;

    // =====================================================================
    // FLYWHEEL PIDF (unchanged from V1)
    // =====================================================================

    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    private static final double FLYWHEEL_TARGET_RPM = 2800.0;
    private static final double FLYWHEEL_TARGET_TPS =
            FLYWHEEL_TARGET_RPM * FLYWHEEL_TICKS_PER_REV / 60.0;

    private static final double FLYWHEEL_P = 100.0;
    private static final double FLYWHEEL_I = 0.0;
    private static final double FLYWHEEL_D = 0.0;
    private static final double FLYWHEEL_F = 12.7;

    // =====================================================================
    // TURRET GEOMETRY (goBILDA 5203, 435 RPM, 13.7:1 -> 384.5 PPR at output shaft)
    // =====================================================================

    private static final double MOTOR_TICKS_PER_REV = 384.5;
    private static final double TURRET_GEAR_RATIO = 2.75;
    private static final double TURRET_TICKS_PER_REV =
            MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO;           // ~1057.4

    // Turret angle (deg) = ticks / TURRET_TICKS_PER_REV * 360 * TURRET_ANGLE_SIGN
    private static final double TURRET_ANGLE_SIGN = 1.0;

    // In V1, D-pad RIGHT = negative motor power = decreasing ticks. This is the angle-space
    // direction of "turn right". A positive Limelight tx (target to the right) must move
    // the turret this way.
    private static final double RIGHT_DIR = -TURRET_ANGLE_SIGN;

    // =====================================================================
    // TURRET MOTION PROFILE (softness) - raise these to make it faster/snappier
    // Theoretical turret max is ~949 deg/s (435 RPM / 2.75), so these are conservative.
    // =====================================================================

    private static final double MANUAL_MAX_DEG_PER_SEC = 220.0;   // D-pad speed
    private static final double MANUAL_ACCEL_DEG_PER_SEC2 = 900.0; // D-pad ramp up/down

    private static final double AUTO_MAX_DEG_PER_SEC = 380.0;      // auto-aim speed
    private static final double AUTO_ACCEL_DEG_PER_SEC2 = 1400.0;  // auto-aim ramp

    private static final double MANUAL_LEAD_DEG = 90.0;            // how far ahead D-pad "aims"

    // =====================================================================
    // TURRET PIDF (output is a power command, 1.0 ~= full velocity in RUN_USING_ENCODER)
    // =====================================================================

    // Feedforward: power per (deg/s). 1 / (estimated deg/s at full power).
    private static final double TURRET_FULL_POWER_DEG_PER_SEC = 800.0;
    private static final double TURRET_KV = 1.0 / TURRET_FULL_POWER_DEG_PER_SEC;

    private static final double TURRET_KP = 0.015;   // power per degree of position error
    private static final double TURRET_KI = 0.0;     // leave at 0 unless it stops short
    private static final double TURRET_KD = 0.0004;  // power per deg/s of velocity error
    private static final double TURRET_KS = 0.0;     // static friction boost (usually 0)

    private static final double I_ZONE_DEG = 3.0;
    private static final double I_MAX_POWER = 0.10;

    private static final double HOLD_DEADBAND_DEG = 0.30; // no output inside this when stopped
    private static final double MAX_PROFILE_LAG_DEG = 15.0; // anti-windup if turret is blocked

    private static final double TURRET_MAX_POWER = 0.85;
    private static final double TURRET_SLEW_PER_SEC = 14.0; // max power change per second

    // Optional soft limits (angle-space, relative to where the encoder was reset at INIT).
    // Enable if your wires can't take unlimited rotation.
    private static final boolean ENABLE_SOFT_LIMITS = false;
    private static final double TURRET_MIN_DEG = -200.0;
    private static final double TURRET_MAX_DEG = 200.0;

    // =====================================================================
    // LIMELIGHT / CLUSTER CONFIG
    // =====================================================================

    private static final int APRILTAG_PIPELINE = 0;

    // The 4-tag cluster on the red far-side CELL (BIOBUZZ manual).
    private static final int[] CLUSTER_IDS = {30, 31, 32, 33};

    // true  = Limelight is mounted ON the turret (it rotates with it). tx is then the
    //         remaining error, and the goal is (turret angle at capture time) - tx.
    // false = Limelight is mounted on the robot body, facing forward.
    private static final boolean CAMERA_ON_TURRET = true;

    // Only used when CAMERA_ON_TURRET == false: turret angle (deg) that points straight
    // forward relative to the robot (0 = wherever the encoder was reset at INIT).
    private static final double TURRET_FORWARD_ANGLE_DEG = 0.0;

    // Flip to true if the turret turns AWAY from the tag when locked.
    private static final boolean AUTO_REVERSE = false;

    // Shifts the aim point (deg, + = right). Use to centre on the CELL opening / trim shots.
    private static final double AIM_OFFSET_DEG = 0.0;

    // Ignore Limelight data older than this (ms).
    private static final double MAX_STALENESS_MS = 120.0;

    // Minimum % of cluster tags visible to accept a detection (25 = any single tag).
    private static final double MIN_CLUSTER_PERCENT = 25.0;

    // When 3+ tags are seen, drop any tag this far (deg) from the median estimate.
    private static final double OUTLIER_REJECT_DEG = 2.5;

    // How fast the learned per-tag offsets adapt each time all 4 tags are visible (0..1).
    private static final double OFFSET_LEARN_ALPHA = 0.30;

    // Don't move the goal unless it changed by more than this (kills tiny jitter).
    private static final double GOAL_UPDATE_DEADBAND_DEG = 0.20;

    // Optional: reject clusters that look upside-down (the article's scorable-CELL check).
    // Limelight's roll convention can differ from the FTC SDK's ftcPose.roll, so confirm
    // the telemetry "Cluster roll" reads small when the CELL is upright before enabling.
    private static final boolean ENABLE_ORIENTATION_CHECK = false;
    private static final double MAX_ABS_ROLL_DEG = 90.0;

    // Counter-rotates the turret against robot spin while locked (0 = off, 1 = full).
    // Try 1.0 after basic tracking works. If locked tracking gets WORSE while you spin the
    // robot, set it back to 0 (or flip its sign).
    private static final double YAW_RATE_FF_GAIN = 0.0;

    // =====================================================================
    // STATE
    // =====================================================================

    private boolean intakeOn = false;
    private boolean previousLeftTrigger = false;

    private boolean lockEnabled = false;
    private boolean previousA = false;

    private final SmoothTurretController turretController = new SmoothTurretController();
    private double holdGoal = 0.0;
    private boolean wasManual = false;
    private double lastTurretPowerCmd = 0.0;

    // Turret angle history, used to compensate camera latency.
    private static final int HIST_SIZE = 256;
    private final double[] histT = new double[HIST_SIZE];
    private final double[] histA = new double[HIST_SIZE];
    private int histNext = 0;
    private int histCount = 0;

    // Cluster learning / vision outputs
    private final double[] tagOffsetDeg = new double[4];
    private boolean offsetsLearned = false;
    private double offsetsLearnedAtSec = 0;

    private boolean aimValid = false;
    private double aimGoalAngle = 0.0;
    private double clusterTxDeg = 0.0;
    private int tagsVisible = 0;
    private int tagsUsed = 0;
    private double percentFound = 0.0;
    private double visionAgeMs = 0.0;
    private double clusterRoll = Double.NaN;
    private String visionStatus = "NO TARGET";
    private final boolean[] seenSlot = new boolean[4];
    private final double[] rawTx = new double[4];

    // =====================================================================
    // RUN OP MODE
    // =====================================================================

    @Override
    public void runOpMode() {

        // ---------------- hardware mapping ----------------
        frontLeft = hardwareMap.get(DcMotor.class, "front_left");
        frontRight = hardwareMap.get(DcMotor.class, "front_right");
        backLeft = hardwareMap.get(DcMotor.class, "back_left");
        backRight = hardwareMap.get(DcMotor.class, "back_right");

        intake = hardwareMap.get(DcMotor.class, "intake");
        booster = hardwareMap.get(DcMotor.class, "booster");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        turret = hardwareMap.get(DcMotorEx.class, "turret");

        imu = hardwareMap.get(IMU.class, "imu");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // Faster loop times = smoother turret control
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // ---------------- directions ----------------
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);
        booster.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setDirection(DcMotor.Direction.FORWARD);
        turret.setDirection(DcMotor.Direction.FORWARD);

        // ---------------- modes ----------------
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        booster.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        PIDFCoefficients flywheelPIDF = new PIDFCoefficients(
                FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F);
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDF);

        // Turret: encoder reset, then RUN_USING_ENCODER for the whole OpMode.
        // (RUN_TO_POSITION is no longer used - that was the source of the harsh stop.)
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ---------------- IMU ----------------
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        );
        imu.initialize(parameters);

        // ---------------- Limelight ----------------
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.setPollRateHz(100);
        limelight.start();

        // ---------------- flywheel startup (as in V1) ----------------
        flywheel.setVelocity(FLYWHEEL_TARGET_TPS);

        telemetry.addLine("LimelightV1TeleOp Initialized");
        telemetry.addLine("Limelight pipeline " + APRILTAG_PIPELINE + " | cluster tags 30,31,32,33");
        telemetry.addData("Camera mount", CAMERA_ON_TURRET ? "ON TURRET" : "ON ROBOT BODY");
        telemetry.addLine("A = toggle auto-aim lock | D-pad = manual turret");
        telemetry.addLine("Press START");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        // Start the turret controller from wherever the turret actually is.
        double startAngle = readTurretAngleDeg();
        turretController.reset(startAngle, 0.0);
        holdGoal = startAngle;

        long lastNanos = System.nanoTime();

        // =================================================================
        // MAIN LOOP
        // =================================================================
        while (opModeIsActive()) {

            long nowNanos = System.nanoTime();
            double dt = (nowNanos - lastNanos) * 1e-9;
            lastNanos = nowNanos;
            dt = clamp(dt, 0.001, 0.05);
            double nowSec = nowNanos * 1e-9;

            // ---------------- drivetrain ----------------
            double y = -gamepad1.right_stick_y;
            double x = gamepad1.right_stick_x;
            double rx = gamepad1.left_stick_x;

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);

            double frontLeftPower = (y + x + rx) / denominator;
            double backLeftPower = (y - x + rx) / denominator;
            double frontRightPower = (y - x - rx) / denominator;
            double backRightPower = (y + x - rx) / denominator;

            frontLeft.setPower(frontLeftPower);
            backLeft.setPower(backLeftPower);
            frontRight.setPower(frontRightPower);
            backRight.setPower(backRightPower);

            // ---------------- intake ----------------
            boolean leftTriggerPressed = gamepad1.left_trigger > 0.5;
            if (leftTriggerPressed && !previousLeftTrigger) {
                intakeOn = !intakeOn;
            }
            previousLeftTrigger = leftTriggerPressed;

            if (gamepad1.left_bumper) {
                intake.setPower(-1.0);
            } else if (intakeOn) {
                intake.setPower(1.0);
            } else {
                intake.setPower(0);
            }

            // ---------------- booster ----------------
            booster.setPower(gamepad1.right_trigger > 0.5 ? 1.0 : 0);

            // ---------------- flywheel ----------------
            flywheel.setVelocity(FLYWHEEL_TARGET_TPS);
            double flywheelCurrentTPS = flywheel.getVelocity();
            double flywheelCurrentRPM = flywheelCurrentTPS * 60.0 / FLYWHEEL_TICKS_PER_REV;
            double flywheelError = FLYWHEEL_TARGET_TPS - flywheelCurrentTPS;

            // ---------------- IMU ----------------
            if (gamepad1.x) {
                imu.resetYaw();
            }
            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            double yawRateDegPerSec =
                    imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;

            // ---------------- turret sensing ----------------
            int turretTicks = turret.getCurrentPosition();
            double turretAngle = turretTicks / TURRET_TICKS_PER_REV * 360.0 * TURRET_ANGLE_SIGN;
            double turretVel =
                    turret.getVelocity() / TURRET_TICKS_PER_REV * 360.0 * TURRET_ANGLE_SIGN;
            recordAngle(nowSec, turretAngle);

            // ---------------- lock toggle ----------------
            boolean aPressed = gamepad1.a;
            if (aPressed && !previousA) {
                lockEnabled = !lockEnabled;
                if (lockEnabled) {
                    // Start from a smooth stop so engaging the lock never jerks.
                    holdGoal = turretController.stopPoint(AUTO_ACCEL_DEG_PER_SEC2);
                }
            }
            previousA = aPressed;

            // ---------------- Limelight cluster update ----------------
            updateClusterAim(nowSec);

            // ---------------- turret command ----------------
            boolean dpadRight = gamepad1.dpad_right;
            boolean dpadLeft = gamepad1.dpad_left;
            boolean manual = dpadRight ^ dpadLeft;

            double maxVel;
            double accel;
            double goal;
            String turretStatus;

            if (manual) {
                double dirAngle = dpadRight ? RIGHT_DIR : -RIGHT_DIR;
                goal = turretController.profPos + dirAngle * MANUAL_LEAD_DEG;
                maxVel = MANUAL_MAX_DEG_PER_SEC;
                accel = MANUAL_ACCEL_DEG_PER_SEC2;
                turretStatus = "MANUAL MOVEMENT";
                holdGoal = goal;
            } else {
                if (wasManual) {
                    // D-pad released: decelerate smoothly along the profile and hold there.
                    holdGoal = turretController.stopPoint(MANUAL_ACCEL_DEG_PER_SEC2);
                }

                if (lockEnabled) {
                    maxVel = AUTO_MAX_DEG_PER_SEC;
                    accel = AUTO_ACCEL_DEG_PER_SEC2;
                    if (aimValid) {
                        if (Math.abs(aimGoalAngle - holdGoal) > GOAL_UPDATE_DEADBAND_DEG) {
                            holdGoal = aimGoalAngle;
                        }
                        turretStatus = "AUTO TRACKING";
                    } else {
                        turretStatus = "AUTO - NO TARGET (HOLDING)";
                    }
                } else {
                    maxVel = MANUAL_MAX_DEG_PER_SEC;
                    accel = MANUAL_ACCEL_DEG_PER_SEC2;
                    turretStatus = "POSITION HOLD";
                }

                if (ENABLE_SOFT_LIMITS) {
                    holdGoal = clamp(holdGoal, TURRET_MIN_DEG, TURRET_MAX_DEG);
                }
                goal = holdGoal;
            }
            wasManual = manual;

            if (ENABLE_SOFT_LIMITS) {
                goal = clamp(goal, TURRET_MIN_DEG, TURRET_MAX_DEG);
            }

            double velFF = 0.0;
            if (lockEnabled && !manual) {
                velFF = RIGHT_DIR * yawRateDegPerSec * YAW_RATE_FF_GAIN;
            }

            double out = turretController.update(
                    dt, turretAngle, turretVel, goal, maxVel, accel, velFF);

            // Slew-rate limit + cap, then convert angle-space to motor-space.
            double maxStep = TURRET_SLEW_PER_SEC * dt;
            out = lastTurretPowerCmd + clamp(out - lastTurretPowerCmd, -maxStep, maxStep);
            out = clamp(out, -TURRET_MAX_POWER, TURRET_MAX_POWER);
            lastTurretPowerCmd = out;

            turret.setPower(out * TURRET_ANGLE_SIGN);

            // ---------------- telemetry ----------------
            double turretRotations = turretTicks / TURRET_TICKS_PER_REV * TURRET_ANGLE_SIGN;
            double turretHeading = ((turretAngle % 360.0) + 360.0) % 360.0;

            telemetry.addLine("===== DRIVETRAIN =====");
            telemetry.addData("Front Left", "%.2f", frontLeftPower);
            telemetry.addData("Front Right", "%.2f", frontRightPower);
            telemetry.addData("Back Left", "%.2f", backLeftPower);
            telemetry.addData("Back Right", "%.2f", backRightPower);

            telemetry.addLine("===== MECHANISMS =====");
            telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
            telemetry.addData("Outtake Override", gamepad1.left_bumper);
            telemetry.addData("Booster", gamepad1.right_trigger > 0.5 ? "ON" : "OFF");
            telemetry.addData("Flywheel Target RPM", "%.1f", FLYWHEEL_TARGET_RPM);
            telemetry.addData("Flywheel Current RPM", "%.1f", flywheelCurrentRPM);
            telemetry.addData("Flywheel Error TPS", "%.2f", flywheelError);

            telemetry.addLine("===== LIMELIGHT CLUSTER (30-33) =====");
            telemetry.addData("Auto-Aim Lock", lockEnabled ? "ENABLED" : "DISABLED");
            telemetry.addData("Vision", visionStatus);
            telemetry.addData("Tags visible", "%d/4  (%.0f%%)", tagsVisible, percentFound);
            telemetry.addData("Tags used", tagsUsed);
            telemetry.addData("Seen IDs", seenIdsString());
            telemetry.addData("Cluster tx (deg)", "%.2f", clusterTxDeg);
            telemetry.addData("Center comp",
                    offsetsLearned ? "LEARNED (" + String.format("%.1f", nowSec - offsetsLearnedAtSec)
                                     + "s ago)" : "NOT YET (need all 4 tags once)");
            telemetry.addData("Cluster roll", Double.isNaN(clusterRoll)
                    ? "n/a" : String.format("%.1f", clusterRoll));
            telemetry.addData("Data age", "%.0f ms", visionAgeMs);

            telemetry.addLine("===== TURRET =====");
            telemetry.addData("Turret Status", turretStatus);
            telemetry.addData("Angle (deg)", "%.2f", turretAngle);
            telemetry.addData("Goal (deg)", "%.2f", goal);
            telemetry.addData("Profile pos / vel", "%.1f / %.1f",
                    turretController.profPos, turretController.profVel);
            telemetry.addData("Error (deg)", "%.2f", goal - turretAngle);
            telemetry.addData("Velocity (deg/s)", "%.1f", turretVel);
            telemetry.addData("Power out", "%.3f", out);
            telemetry.addData("Encoder Ticks", turretTicks);
            telemetry.addData("Turret Rotations", "%.3f", turretRotations);
            telemetry.addData("Turret Heading", "%.2f", turretHeading);

            telemetry.addLine("===== IMU =====");
            telemetry.addData("Robot Heading", "%.2f°", heading);
            telemetry.addData("Yaw rate", "%.1f deg/s", yawRateDegPerSec);

            telemetry.update();
        }

        // ---------------- stop everything ----------------
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);

        intake.setPower(0);
        booster.setPower(0);
        flywheel.setPower(0);
        turret.setPower(0);

        limelight.stop();
    }

    // =====================================================================
    // LIMELIGHT: CLUSTER AIM
    // =====================================================================

    private void updateClusterAim(double nowSec) {

        aimValid = false;
        tagsVisible = 0;
        tagsUsed = 0;
        percentFound = 0;
        clusterRoll = Double.NaN;
        Arrays.fill(seenSlot, false);

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            visionStatus = "NO RESULT";
            return;
        }

        double staleness = result.getStaleness();
        if (staleness > MAX_STALENESS_MS) {
            visionStatus = "STALE DATA";
            return;
        }

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) {
            visionStatus = "NO TAGS";
            return;
        }

        // ---- gather the cluster's member tags ----
        double[] area = new double[4];
        LLResultTypes.FiducialResult biggest = null;
        double biggestArea = -1;

        for (LLResultTypes.FiducialResult f : fiducials) {
            int slot = slotOf(f.getFiducialId());
            if (slot < 0) {
                continue;
            }
            seenSlot[slot] = true;
            rawTx[slot] = f.getTargetXDegrees();
            area[slot] = Math.max(f.getTargetArea(), 1e-6);
            if (f.getTargetArea() > biggestArea) {
                biggestArea = f.getTargetArea();
                biggest = f;
            }
        }

        for (int i = 0; i < 4; i++) {
            if (seenSlot[i]) {
                tagsVisible++;
            }
        }

        if (tagsVisible == 0) {
            visionStatus = "NO CLUSTER TAGS";
            return;
        }

        percentFound = 100.0 * tagsVisible / 4.0;
        if (percentFound < MIN_CLUSTER_PERCENT) {
            visionStatus = "CLUSTER TOO PARTIAL";
            return;
        }

        // ---- optional orientation (right-side-up) check ----
        if (biggest != null) {
            clusterRoll = rollOf(biggest);
        }
        if (ENABLE_ORIENTATION_CHECK && !Double.isNaN(clusterRoll)
                && Math.abs(clusterRoll) > MAX_ABS_ROLL_DEG) {
            visionStatus = "UPSIDE-DOWN CLUSTER (IGNORED)";
            return;
        }

        // ---- learn each tag's offset from cluster centre when all 4 are visible ----
        if (tagsVisible == 4) {
            double mean = 0;
            for (int i = 0; i < 4; i++) {
                mean += rawTx[i];
            }
            mean /= 4.0;

            for (int i = 0; i < 4; i++) {
                double dev = rawTx[i] - mean;
                if (!offsetsLearned) {
                    tagOffsetDeg[i] = dev;
                } else {
                    tagOffsetDeg[i] += OFFSET_LEARN_ALPHA * (dev - tagOffsetDeg[i]);
                }
            }
            offsetsLearned = true;
            offsetsLearnedAtSec = nowSec;
        }

        // ---- each visible tag's estimate of the CLUSTER CENTRE ----
        double[] est = new double[4];
        boolean[] use = new boolean[4];
        int count = 0;
        for (int i = 0; i < 4; i++) {
            if (!seenSlot[i]) {
                continue;
            }
            est[i] = rawTx[i] - (offsetsLearned ? tagOffsetDeg[i] : 0.0);
            use[i] = true;
            count++;
        }

        // ---- outlier rejection (needs 3+ tags to be meaningful) ----
        if (count >= 3) {
            double[] vals = new double[count];
            int k = 0;
            for (int i = 0; i < 4; i++) {
                if (use[i]) {
                    vals[k++] = est[i];
                }
            }
            Arrays.sort(vals);
            double median = (count % 2 == 1)
                    ? vals[count / 2]
                    : 0.5 * (vals[count / 2 - 1] + vals[count / 2]);

            for (int i = 0; i < 4; i++) {
                if (use[i] && Math.abs(est[i] - median) > OUTLIER_REJECT_DEG) {
                    use[i] = false;
                }
            }
        }

        // ---- area-weighted average of the remaining estimates ----
        double sum = 0;
        double wSum = 0;
        for (int i = 0; i < 4; i++) {
            if (use[i]) {
                sum += est[i] * area[i];
                wSum += area[i];
                tagsUsed++;
            }
        }
        if (wSum <= 0 || tagsUsed == 0) {
            visionStatus = "NO USABLE TAGS";
            return;
        }
        clusterTxDeg = sum / wSum;

        // ---- latency compensation ----
        double ageMs = staleness + result.getCaptureLatency() + result.getTargetingLatency();
        ageMs = clamp(ageMs, 0.0, 300.0);
        visionAgeMs = ageMs;

        double referenceAngle = CAMERA_ON_TURRET
                ? angleAt(nowSec - ageMs / 1000.0)   // where the turret was when the image was taken
                : TURRET_FORWARD_ANGLE_DEG;

        double aimSign = AUTO_REVERSE ? -1.0 : 1.0;
        aimGoalAngle = referenceAngle + RIGHT_DIR * aimSign * (clusterTxDeg + AIM_OFFSET_DEG);

        aimValid = true;
        visionStatus = (tagsVisible == 4 ? "CLUSTER FULL" : "CLUSTER PARTIAL")
                + (offsetsLearned ? "" : " (uncompensated)");
    }

    private static int slotOf(int id) {
        for (int i = 0; i < CLUSTER_IDS.length; i++) {
            if (CLUSTER_IDS[i] == id) {
                return i;
            }
        }
        return -1;
    }

    private String seenIdsString() {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            if (seenSlot[i]) {
                if (sb.length() > 0) {
                    sb.append(", ");
                }
                sb.append(CLUSTER_IDS[i]);
            }
        }
        return sb.length() == 0 ? "none" : sb.toString();
    }

    private double rollOf(LLResultTypes.FiducialResult f) {
        try {
            Pose3D pose = f.getTargetPoseCameraSpace();
            if (pose == null) {
                return Double.NaN;
            }
            return pose.getOrientation().getRoll(AngleUnit.DEGREES);
        } catch (Exception e) {
            return Double.NaN;
        }
    }

    // =====================================================================
    // TURRET ANGLE HISTORY (for camera latency compensation)
    // =====================================================================

    private double readTurretAngleDeg() {
        return turret.getCurrentPosition() / TURRET_TICKS_PER_REV * 360.0 * TURRET_ANGLE_SIGN;
    }

    private void recordAngle(double t, double a) {
        histT[histNext] = t;
        histA[histNext] = a;
        histNext = (histNext + 1) % HIST_SIZE;
        if (histCount < HIST_SIZE) {
            histCount++;
        }
    }

    private double angleAt(double t) {
        if (histCount == 0) {
            return 0.0;
        }
        int newest = (histNext - 1 + HIST_SIZE) % HIST_SIZE;
        if (t >= histT[newest]) {
            return histA[newest];
        }
        int newer = newest;
        for (int k = 1; k < histCount; k++) {
            int older = (newest - k + HIST_SIZE) % HIST_SIZE;
            if (histT[older] <= t) {
                double span = histT[newer] - histT[older];
                if (span <= 1e-6) {
                    return histA[older];
                }
                double f = (t - histT[older]) / span;
                return histA[older] + f * (histA[newer] - histA[older]);
            }
            newer = older;
        }
        return histA[newer]; // older than the whole buffer: use the oldest sample
    }

    // =====================================================================
    // UTIL
    // =====================================================================

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    // =====================================================================
    // SMOOTH PROFILED PIDF TURRET CONTROLLER
    // =====================================================================

    private static class SmoothTurretController {

        double profPos = 0.0;   // profile position (deg)
        double profVel = 0.0;   // profile velocity (deg/s)
        double integral = 0.0;

        void reset(double pos, double vel) {
            profPos = pos;
            profVel = vel;
            integral = 0.0;
        }

        /** Where the profile would come to rest if told to stop right now. */
        double stopPoint(double accel) {
            return profPos + profVel * Math.abs(profVel) / (2.0 * accel);
        }

        /**
         * @return power command in ANGLE space (caller converts to motor direction).
         */
        double update(double dt, double measPos, double measVel,
                      double goal, double maxVel, double accel, double extraVelFF) {

            // ---------- 1. advance the motion profile toward the goal ----------
            double err = goal - profPos;
            double absErr = Math.abs(err);

            double vDes = Math.signum(err) * Math.min(maxVel, Math.sqrt(2.0 * accel * absErr));
            double dvMax = accel * dt;
            profVel += clamp(vDes - profVel, -dvMax, dvMax);

            double prevPos = profPos;
            profPos += profVel * dt;

            // Crossed the goal this step -> land exactly on it.
            if ((goal - profPos) * (goal - prevPos) < 0) {
                profPos = goal;
                profVel = 0.0;
            }
            if (absErr < 0.02 && Math.abs(profVel) < 2.0) {
                profPos = goal;
                profVel = 0.0;
            }

            // Never let the profile run away from a blocked/stalled turret.
            double lo = measPos - MAX_PROFILE_LAG_DEG;
            double hi = measPos + MAX_PROFILE_LAG_DEG;
            if (profPos < lo || profPos > hi) {
                profPos = clamp(profPos, lo, hi);
            }

            // ---------- 2. PIDF to follow the profile ----------
            double posErr = profPos - measPos;
            double velErr = profVel - measVel;

            boolean profileIdle = Math.abs(profVel) < 1.0 && Math.abs(goal - profPos) < 0.05;

            if (profileIdle && Math.abs(posErr) <= HOLD_DEADBAND_DEG) {
                integral = 0.0;
                return 0.0;
            }

            if (TURRET_KI != 0.0 && Math.abs(posErr) < I_ZONE_DEG) {
                integral += posErr * dt;
                double iLimit = I_MAX_POWER / TURRET_KI;
                integral = clamp(integral, -iLimit, iLimit);
            } else {
                integral = 0.0;
            }

            double out = TURRET_KV * (profVel + extraVelFF)
                    + TURRET_KP * posErr
                    + TURRET_KI * integral
                    + TURRET_KD * velErr;

            if (TURRET_KS != 0.0 && Math.abs(posErr) > 1.0) {
                out += TURRET_KS * Math.signum(out != 0.0 ? out : posErr);
            }

            return out;
        }
    }
}