
package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "V1TeleOp", group = "Competition")
public class V1TeleOp extends LinearOpMode {

    // ==============================
    // DRIVETRAIN
    // ==============================

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    // ==============================
    // MECHANISMS
    // ==============================

    private DcMotor intake;
    private DcMotor booster;
    private DcMotorEx flywheel;

    // ==============================
    // TURRET
    // ==============================

    private DcMotorEx turret;

    // ==============================
    // PINPOINT
    // ==============================

    private GoBildaPinpointDriver pinpoint;

    // ==============================
    // FLOWER SERVO
    // ==============================

    private Servo flower;

    private static final double FLOWER_START_POSITION = 0.5;
    private static final double FLOWER_STEP = 0.1;

    private static final double FLOWER_MIN_POSITION = 0.0;
    private static final double FLOWER_MAX_POSITION = 1.0;

    private double flowerPosition = FLOWER_START_POSITION;

    private boolean previousY = false;
    private boolean previousA = false;

    // ==============================
    // FLYWHEEL PIDF SETTINGS
    // ==============================

    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;

    private static final double FLYWHEEL_TARGET_RPM = 2800.0;

    private static final double FLYWHEEL_TARGET_TPS =
            FLYWHEEL_TARGET_RPM * FLYWHEEL_TICKS_PER_REV / 60.0;

    private static final double FLYWHEEL_P = 100.0;
    private static final double FLYWHEEL_I = 0.0;
    private static final double FLYWHEEL_D = 0.0;
    private static final double FLYWHEEL_F = 12.7;

    // ==============================
    // TURRET SETTINGS
    // ==============================

    private static final double TURRET_POWER = 1.0;

    private static final double MOTOR_TICKS_PER_REV = 384.5;
    private static final double TURRET_GEAR_RATIO = 2.75;

    private static final double TURRET_TICKS_PER_REV =
            MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO;

    private static final double TURRET_ANGLE_SIGN = 1.0;

    private boolean turretWasMoving = false;

    // ==============================
    // INTAKE SETTINGS
    // ==============================

    private boolean intakeOn = false;
    private boolean previousLeftTrigger = false;

    @Override
    public void runOpMode() {

        // ==============================
        // HARDWARE MAPPING
        // ==============================

        frontLeft = hardwareMap.get(DcMotor.class, "front_left");
        frontRight = hardwareMap.get(DcMotor.class, "front_right");
        backLeft = hardwareMap.get(DcMotor.class, "back_left");
        backRight = hardwareMap.get(DcMotor.class, "back_right");

        intake = hardwareMap.get(DcMotor.class, "intake");
        booster = hardwareMap.get(DcMotor.class, "booster");

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        turret = hardwareMap.get(DcMotorEx.class, "turret");

        // goBILDA Pinpoint
        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );

        // Flower positional servo
        flower = hardwareMap.get(Servo.class, "flower");

        // ==============================
        // MOTOR DIRECTIONS
        // ==============================

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);
        booster.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setDirection(DcMotor.Direction.FORWARD);
        turret.setDirection(DcMotor.Direction.FORWARD);

        // ==============================
        // MOTOR MODES
        // ==============================

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        booster.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // ==============================
        // FLYWHEEL PIDF CONFIGURATION
        // ==============================

        PIDFCoefficients flywheelPIDF = new PIDFCoefficients(
                FLYWHEEL_P,
                FLYWHEEL_I,
                FLYWHEEL_D,
                FLYWHEEL_F
        );

        flywheel.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                flywheelPIDF
        );

        // ==============================
        // TURRET ENCODER RESET
        // ==============================

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // ==============================
        // ZERO POWER BEHAVIOR
        // ==============================

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ==============================
        // FLOWER INITIALIZATION
        // ==============================

        flowerPosition = FLOWER_START_POSITION;
        flower.setPosition(flowerPosition);

        // ==============================
        // PINPOINT INITIALIZATION
        // ==============================

        // The Pinpoint has its own onboard IMU.
        // Keep the robot stationary during its IMU calibration.

        // ==============================
        // FLYWHEEL STARTUP
        // ==============================

        flywheel.setVelocity(FLYWHEEL_TARGET_TPS);

        telemetry.addLine("V1TeleOp Initialized");
        telemetry.addData("Flywheel Target RPM", FLYWHEEL_TARGET_RPM);
        telemetry.addData("Flower Position", "%.2f", flowerPosition);
        telemetry.addLine("Flower: Y = Up, A = Down");
        telemetry.addLine("Turret: Hold D-pad to move");
        telemetry.addLine("Heading: Pinpoint IMU");
        telemetry.update();

        waitForStart();

        // ==============================
        // MAIN CONTROL LOOP
        // ==============================

        while (opModeIsActive()) {

            // ==============================
            // DRIVETRAIN
            // ==============================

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

            frontLeft.setPower(frontLeftPower);
            backLeft.setPower(backLeftPower);
            frontRight.setPower(frontRightPower);
            backRight.setPower(backRightPower);

            // ==============================
            // INTAKE TOGGLE
            // ==============================

            boolean leftTriggerPressed =
                    gamepad1.left_trigger > 0.5;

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

            // ==============================
            // BOOSTER
            // ==============================

            if (gamepad1.right_trigger > 0.5) {
                booster.setPower(1.0);
            } else {
                booster.setPower(0);
            }

            // ==============================
            // FLYWHEEL VELOCITY CONTROL
            // ==============================

            flywheel.setVelocity(FLYWHEEL_TARGET_TPS);

            double flywheelCurrentTPS = flywheel.getVelocity();

            double flywheelCurrentRPM =
                    flywheelCurrentTPS * 60.0 / FLYWHEEL_TICKS_PER_REV;

            double flywheelError =
                    FLYWHEEL_TARGET_TPS - flywheelCurrentTPS;

            // ==============================
            // TURRET CONTROLS
            // ==============================

            boolean turretRight = gamepad1.dpad_right;
            boolean turretLeft = gamepad1.dpad_left;

            if (turretRight || turretLeft) {

                if (turret.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
                    turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                }

                if (turretRight && !turretLeft) {
                    turret.setPower(-TURRET_POWER);
                }
                else if (turretLeft && !turretRight) {
                    turret.setPower(TURRET_POWER);
                }
                else {
                    turret.setPower(0);
                }

                turretWasMoving = true;

            } else {

                if (turretWasMoving) {

                    int stoppingPosition = turret.getCurrentPosition();

                    turret.setTargetPosition(stoppingPosition);
                    turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    turret.setPower(1.0);

                    turretWasMoving = false;
                }
            }

            // ==============================
            // FLOWER SERVO CONTROLS
            // ==============================

            boolean yPressed = gamepad1.y;
            boolean aPressed = gamepad1.a;

            // Y: Increase position by 0.1
            if (yPressed && !previousY && !aPressed) {

                flowerPosition += FLOWER_STEP;

            }

            // A: Decrease position by 0.1
            else if (aPressed && !previousA && !yPressed) {

                flowerPosition -= FLOWER_STEP;

            }

            // Keep servo position between 0.0 and 1.0
            flowerPosition = Math.max(
                    FLOWER_MIN_POSITION,
                    Math.min(FLOWER_MAX_POSITION, flowerPosition)
            );

            flower.setPosition(flowerPosition);

            previousY = yPressed;
            previousA = aPressed;

            // ==============================
            // PINPOINT HEADING
            // ==============================

            // Update Pinpoint readings each loop
            pinpoint.update();

            // X resets the Pinpoint heading reference
            if (gamepad1.x) {
                pinpoint.setHeading(0, AngleUnit.DEGREES);
            }

            double heading = pinpoint.getHeading(AngleUnit.DEGREES);

            // ==============================
            // TURRET ENCODER CALCULATIONS
            // ==============================

            int turretTicks = turret.getCurrentPosition();

            double motorRotations =
                    turretTicks / MOTOR_TICKS_PER_REV;

            double turretRotations =
                    (turretTicks / TURRET_TICKS_PER_REV)
                            * TURRET_ANGLE_SIGN;

            double turretDegrees = turretRotations * 360.0;

            double turretHeading =
                    ((turretDegrees % 360.0) + 360.0) % 360.0;

            double motorVelocityTPS = turret.getVelocity();

            double motorRPM =
                    motorVelocityTPS * 60.0 / MOTOR_TICKS_PER_REV;

            double turretRPM =
                    (motorRPM / TURRET_GEAR_RATIO)
                            * TURRET_ANGLE_SIGN;

            double turretDegreesPerSecond =
                    turretRPM * 6.0;

            // ==============================
            // TELEMETRY
            // ==============================

            telemetry.addLine("===== DRIVETRAIN =====");

            telemetry.addData("Front Left", "%.2f", frontLeftPower);
            telemetry.addData("Front Right", "%.2f", frontRightPower);
            telemetry.addData("Back Left", "%.2f", backLeftPower);
            telemetry.addData("Back Right", "%.2f", backRightPower);

            telemetry.addLine("===== MECHANISMS =====");

            telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
            telemetry.addData("Outtake Override", gamepad1.left_bumper);
            telemetry.addData(
                    "Booster",
                    gamepad1.right_trigger > 0.5 ? "ON" : "OFF"
            );

            telemetry.addData("Flywheel Target RPM", "%.1f", FLYWHEEL_TARGET_RPM);
            telemetry.addData("Flywheel Current RPM", "%.1f", flywheelCurrentRPM);
            telemetry.addData("Flywheel Target TPS", "%.2f", FLYWHEEL_TARGET_TPS);
            telemetry.addData("Flywheel Current TPS", "%.2f", flywheelCurrentTPS);
            telemetry.addData("Flywheel Error TPS", "%.2f", flywheelError);

            telemetry.addData("Flywheel P", FLYWHEEL_P);
            telemetry.addData("Flywheel I", FLYWHEEL_I);
            telemetry.addData("Flywheel D", FLYWHEEL_D);
            telemetry.addData("Flywheel F", FLYWHEEL_F);

            telemetry.addLine("===== TURRET =====");

            telemetry.addData(
                    "Turret Status",
                    turretWasMoving ? "MANUAL MOVEMENT" : "POSITION HOLD"
            );

            telemetry.addData("Turret Power", TURRET_POWER);
            telemetry.addData("Encoder Ticks", turretTicks);

            telemetry.addData("Motor Rotations", "%.3f", motorRotations);
            telemetry.addData("Turret Rotations", "%.3f", turretRotations);

            telemetry.addData("Total Turret Degrees", "%.2f", turretDegrees);
            telemetry.addData("Turret Heading", "%.2f", turretHeading);

            telemetry.addData("Motor RPM", "%.2f", motorRPM);
            telemetry.addData("Turret RPM", "%.2f", turretRPM);

            telemetry.addData(
                    "Turret Degrees/Second",
                    "%.2f",
                    turretDegreesPerSecond
            );

            telemetry.addData(
                    "Turret Ticks/Revolution",
                    "%.2f",
                    TURRET_TICKS_PER_REV
            );

            telemetry.addLine("===== FLOWER SERVO =====");

            telemetry.addData("Flower Position", "%.2f", flowerPosition);
            telemetry.addData("Flower Up (Y)", "Increase by 0.1");
            telemetry.addData("Flower Down (A)", "Decrease by 0.1");

            telemetry.addLine("===== PINPOINT IMU =====");

            telemetry.addData("Robot Heading", "%.2f°", heading);

            telemetry.update();
        }

        // ==============================
        // STOP ALL MOTORS
        // ==============================

        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);

        intake.setPower(0);
        booster.setPower(0);
        flywheel.setPower(0);
        turret.setPower(0);
    }
}