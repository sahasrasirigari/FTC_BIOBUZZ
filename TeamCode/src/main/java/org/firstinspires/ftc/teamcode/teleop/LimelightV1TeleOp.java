
package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;

@TeleOp(name = "LimelightV1TeleOp", group = "Competition")

public class LimelightV1TeleOp extends LinearOpMode {

    // =========================================
    // HARDWARE
    // =========================================

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    private DcMotor intake;
    private DcMotor booster;
    private DcMotor flywheel;

    private Servo turret1;

    private IMU imu;

    private Limelight3A limelight;


    // =========================================
    // INTAKE STATE
    // =========================================

    private boolean intakeRunning = false;
    private boolean previousLeftTrigger = false;


    // =========================================
    // LIMELIGHT STATE
    // =========================================

    private boolean limelightLockEnabled = false;
    private boolean previousA = false;

    private int detectedTagID = -1;

    private double targetError = 0;


    // =========================================
    // TURRET CONFIGURATION
    // =========================================

    private double turretPosition = 0.53;

    private static final double TURRET_CENTER = 0.53;

    private static final double TURRET_RIGHT_LIMIT = 0.22;

    private static final double TURRET_WRAP_POSITION = 0.83;

    private static final double TURRET_STEP = 0.0025;


    // =========================================
    // LIMELIGHT CONFIGURATION
    // =========================================

    private static final int APRILTAG_PIPELINE = 0;

    private static final int[] VALID_TAGS = {
            30
    };

    private static final double AIM_DEADBAND = 1.0;

    private static final double AUTO_TURRET_GAIN = 0.0008;

    private static final double MAX_AUTO_STEP = 0.006;

    // Change to true if turret moves away from the tag.
    private static final boolean AUTO_REVERSE = false;


    // =========================================
    // MOTOR POWERS
    // =========================================

    private static final double INTAKE_POWER = 1.0;

    private static final double BOOSTER_POWER = 1.0;

    private static final double FLYWHEEL_POWER = 0.75;

    private static final double DRIVE_SPEED = 1.0;


    // =========================================
    // RUN OP MODE
    // =========================================

    @Override
    public void runOpMode() {

        // =====================================
        // HARDWARE INITIALIZATION
        // =====================================

        frontLeft = hardwareMap.get(DcMotor.class, "front_left");
        frontRight = hardwareMap.get(DcMotor.class, "front_right");
        backLeft = hardwareMap.get(DcMotor.class, "back_left");
        backRight = hardwareMap.get(DcMotor.class, "back_right");

        intake = hardwareMap.get(DcMotor.class, "intake");
        booster = hardwareMap.get(DcMotor.class, "booster");
        flywheel = hardwareMap.get(DcMotor.class, "flywheel");

        turret1 = hardwareMap.get(Servo.class, "turret1");

        imu = hardwareMap.get(IMU.class, "imu");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");


        // =====================================
        // MOTOR CONFIGURATION
        // =====================================

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);
        booster.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setDirection(DcMotor.Direction.FORWARD);

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        booster.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        // =====================================
        // TURRET INITIALIZATION
        // =====================================

        turretPosition = TURRET_CENTER;

        turret1.setPosition(turretPosition);


        // =====================================
        // IMU INITIALIZATION
        // =====================================

        RevHubOrientationOnRobot orientation =
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                );

        imu.initialize(new IMU.Parameters(orientation));

        imu.resetYaw();


        // =====================================
        // LIMELIGHT INITIALIZATION
        // =====================================

        limelight.pipelineSwitch(APRILTAG_PIPELINE);

        limelight.start();


        // =====================================
        // INITIAL TELEMETRY
        // =====================================

        telemetry.addLine("LIMELIGHT V1 TELEOP");
        telemetry.addLine("--------------------------");
        telemetry.addLine("Limelight Initialized");
        telemetry.addLine("AprilTag Pipeline: 0");
        telemetry.addLine("Tracking Tags: 30, 31, 32, 33");
        telemetry.addLine("Press START to begin.");

        telemetry.update();


        waitForStart();

        if (isStopRequested()) {
            limelight.stop();
            return;
        }


        // Automatically start flywheel
        flywheel.setPower(FLYWHEEL_POWER);


        // =====================================
        // MAIN TELEOP LOOP
        // =====================================

        while (opModeIsActive()) {

            // =================================
            // 1. MECANUM DRIVETRAIN
            // =================================

            double y = -gamepad1.right_stick_y;

            double x = gamepad1.right_stick_x;

            double rx = gamepad1.left_stick_x;

            double denominator = Math.max(
                    Math.abs(y) + Math.abs(x) + Math.abs(rx),
                    1.0
            );

            double frontLeftPower =
                    (y + x + rx) / denominator;

            double backLeftPower =
                    (y - x + rx) / denominator;

            double frontRightPower =
                    (y - x - rx) / denominator;

            double backRightPower =
                    (y + x - rx) / denominator;

            frontLeft.setPower(frontLeftPower * DRIVE_SPEED);
            backLeft.setPower(backLeftPower * DRIVE_SPEED);

            frontRight.setPower(frontRightPower * DRIVE_SPEED);
            backRight.setPower(backRightPower * DRIVE_SPEED);


            // =================================
            // 2. LIMELIGHT LOCK TOGGLE
            // =================================

            boolean aPressed = gamepad1.a;

            if (aPressed && !previousA) {

                limelightLockEnabled = !limelightLockEnabled;

                detectedTagID = -1;
                targetError = 0;
            }

            previousA = aPressed;


            // =================================
            // 3. TURRET CONTROL
            // =================================

            if (limelightLockEnabled) {

                autoAimTurret();

            } else {

                // Manual D-pad control

                if (gamepad1.dpad_right) {

                    turretPosition -= TURRET_STEP;

                    if (turretPosition < TURRET_RIGHT_LIMIT) {
                        turretPosition = TURRET_WRAP_POSITION;
                    }

                } else if (gamepad1.dpad_left) {

                    turretPosition += TURRET_STEP;

                    if (turretPosition > TURRET_WRAP_POSITION) {
                        turretPosition = TURRET_RIGHT_LIMIT;
                    }
                }

                turret1.setPosition(turretPosition);
            }


            // =================================
            // 4. INTAKE TOGGLE
            // =================================

            boolean leftTriggerPressed =
                    gamepad1.left_trigger > 0.5;

            if (leftTriggerPressed && !previousLeftTrigger) {

                intakeRunning = !intakeRunning;
            }

            previousLeftTrigger = leftTriggerPressed;


            // =================================
            // 5. INTAKE / OUTTAKE
            // =================================

            if (gamepad1.left_bumper) {

                intake.setPower(-INTAKE_POWER);

            } else if (intakeRunning) {

                intake.setPower(INTAKE_POWER);

            } else {

                intake.setPower(0);
            }


            // =================================
            // 6. BOOSTER CONTROL
            // =================================

            if (gamepad1.right_trigger > 0.5) {

                booster.setPower(BOOSTER_POWER);

            } else {

                booster.setPower(0);
            }


            // =================================
            // 7. FLYWHEEL CONTROL
            // =================================

            flywheel.setPower(FLYWHEEL_POWER);


            // =================================
            // 8. IMU RESET
            // =================================

            if (gamepad1.x) {
                imu.resetYaw();
            }

            double heading = imu.getRobotYawPitchRollAngles()
                    .getYaw(AngleUnit.DEGREES);


            // =================================
            // 9. TELEMETRY
            // =================================

            telemetry.addLine("===== LIMELIGHT V1 TELEOP =====");

            telemetry.addData("Heading", "%.2f degrees", heading);

            telemetry.addLine("--------------------------");

            telemetry.addData(
                    "Limelight Lock",
                    limelightLockEnabled ? "ENABLED" : "DISABLED"
            );

            telemetry.addData(
                    "Detected AprilTag",
                    detectedTagID == -1 ? "NONE" : detectedTagID
            );

            telemetry.addData(
                    "Target Error",
                    "%.2f degrees",
                    targetError
            );

            telemetry.addData(
                    "Turret Position",
                    "%.4f",
                    turretPosition
            );

            telemetry.addData(
                    "Turret Control",
                    limelightLockEnabled ? "AUTOMATIC" : "MANUAL"
            );

            telemetry.addLine("--------------------------");

            telemetry.addData("Intake",
                    intakeRunning ? "ON" : "OFF");

            telemetry.addData("Outtake Override",
                    gamepad1.left_bumper ? "ACTIVE" : "INACTIVE");

            telemetry.addData("Booster",
                    gamepad1.right_trigger > 0.5 ? "ON" : "OFF");

            telemetry.addData("Flywheel", "RUNNING");

            telemetry.addLine("--------------------------");

            telemetry.addData("Front Left", "%.2f", frontLeftPower);
            telemetry.addData("Front Right", "%.2f", frontRightPower);
            telemetry.addData("Back Left", "%.2f", backLeftPower);
            telemetry.addData("Back Right", "%.2f", backRightPower);

            telemetry.update();
        }


        // =====================================
        // STOP ALL MOTORS
        // =====================================

        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);

        intake.setPower(0);
        booster.setPower(0);
        flywheel.setPower(0);

        limelight.stop();
    }


    // =========================================
    // AUTOMATIC LIMELIGHT AIMING
    // =========================================

    private void autoAimTurret() {

        LLResult result = limelight.getLatestResult();

        detectedTagID = -1;
        targetError = 0;

        // Check valid Limelight result
        if (result == null || !result.isValid()) {
            return;
        }

        // Retrieve detected AprilTags
        List<LLResultTypes.FiducialResult> fiducials =
                result.getFiducialResults();

        if (fiducials == null || fiducials.isEmpty()) {
            return;
        }


        // =====================================
        // SELECT LARGEST VALID APRILTAG
        // =====================================

        LLResultTypes.FiducialResult bestTarget = null;

        double largestArea = -1;

        for (LLResultTypes.FiducialResult tag : fiducials) {

            int id = tag.getFiducialId();

            boolean validTag = false;

            for (int validID : VALID_TAGS) {

                if (id == validID) {
                    validTag = true;
                    break;
                }
            }

            if (!validTag) {
                continue;
            }

            if (tag.getTargetArea() > largestArea) {

                largestArea = tag.getTargetArea();

                bestTarget = tag;
            }
        }


        // =====================================
        // NO VALID TAG
        // =====================================

        if (bestTarget == null) {
            return;
        }


        // =====================================
        // GET TARGET INFORMATION
        // =====================================

        detectedTagID = bestTarget.getFiducialId();

        targetError = bestTarget.getTargetXDegrees();


        // =====================================
        // TARGET CENTERED
        // =====================================

        if (Math.abs(targetError) <= AIM_DEADBAND) {
            return;
        }


        // =====================================
        // CALCULATE SERVO ADJUSTMENT
        // =====================================

        double adjustment = targetError * AUTO_TURRET_GAIN;

        adjustment = Math.max(
                -MAX_AUTO_STEP,
                Math.min(MAX_AUTO_STEP, adjustment)
        );


        // =====================================
        // ROTATE TURRET
        // =====================================

        if (!AUTO_REVERSE) {

            turretPosition -= adjustment;

        } else {

            turretPosition += adjustment;
        }


        // =====================================
        // 360 DEGREE WRAPAROUND
        // =====================================

        if (turretPosition < TURRET_RIGHT_LIMIT) {

            turretPosition = TURRET_WRAP_POSITION;

        } else if (turretPosition > TURRET_WRAP_POSITION) {

            turretPosition = TURRET_RIGHT_LIMIT;
        }


        // =====================================
        // APPLY POSITION
        // =====================================

        turret1.setPosition(turretPosition);
    }
}