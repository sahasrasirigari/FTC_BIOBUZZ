
package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "Flywheel PIDF Tuner", group = "Competition")
public class PIDFTuner extends OpMode {

    private DcMotorEx flywheelMotor;
    private DcMotor intake;
    private DcMotorEx booster;

    // Flywheel encoder configuration
    private static final double TICKS_PER_REV = 28.0;

    // Initial flywheel target
    private double targetRPM = 2800.0;

    // Target RPM adjustment
    private static final double TARGET_STEP_RPM = 10.0;

    // Flywheel PIDF values
    private double P = 100.0;
    private double I = 0.0;
    private double D = 0.0;
    private double F = 12.7;

    // PIDF adjustment steps
    private final double[] stepSizes = {
            10.0,
            1.0,
            0.1,
            0.001,
            0.0001
    };

    private int stepIndex = 1;

    // Booster target
    private static final double BOOSTER_TARGET_RPM = 1500.0;
    private double boosterTicksPerRev;

    // Intake toggle state
    private boolean intakeOn = false;
    private boolean previousLeftTrigger = false;

    @Override
    public void init() {

        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheel");
        intake = hardwareMap.get(DcMotor.class, "intake");
        booster = hardwareMap.get(DcMotorEx.class, "booster");

        // Flywheel configuration
        flywheelMotor.setDirection(DcMotor.Direction.FORWARD);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Intake configuration
        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Booster configuration
        booster.setDirection(DcMotor.Direction.FORWARD);
        booster.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        booster.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Read encoder resolution from configured motor type
        boosterTicksPerRev = booster.getMotorType().getTicksPerRev();

        telemetry.addLine("Flywheel PIDF Tuner Initialized");
        telemetry.addData("Flywheel Target", "%.0f RPM", targetRPM);
        telemetry.addData("Booster Target", "%.0f RPM", BOOSTER_TARGET_RPM);
        telemetry.addData("Booster Ticks/Rev", "%.2f", boosterTicksPerRev);
        telemetry.update();
    }

    @Override
    public void loop() {

        // -----------------------------------------
        // TARGET RPM CONTROLS
        // -----------------------------------------

        if (gamepad1.yWasPressed()) {
            targetRPM += TARGET_STEP_RPM;
        }

        if (gamepad1.aWasPressed()) {
            targetRPM = Math.max(0, targetRPM - TARGET_STEP_RPM);
        }

        // -----------------------------------------
        // PIDF ADJUSTMENT STEP
        // -----------------------------------------

        if (gamepad1.bWasPressed()) {
            stepIndex++;

            if (stepIndex >= stepSizes.length) {
                stepIndex = 0;
            }
        }

        double step = stepSizes[stepIndex];

        // -----------------------------------------
        // FEEDFORWARD ADJUSTMENT
        // -----------------------------------------

        if (gamepad1.dpadRightWasPressed()) {
            F += step;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            F -= step;
        }

        // -----------------------------------------
        // PROPORTIONAL ADJUSTMENT
        // -----------------------------------------

        if (gamepad1.dpadUpWasPressed()) {
            P += step;
        }

        if (gamepad1.dpadDownWasPressed()) {
            P -= step;
        }

        // -----------------------------------------
        // APPLY FLYWHEEL PIDF
        // -----------------------------------------

        PIDFCoefficients pidf = new PIDFCoefficients(P, I, D, F);

        flywheelMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                pidf
        );

        // -----------------------------------------
        // FLYWHEEL VELOCITY CONTROL
        // -----------------------------------------

        double targetVelocityTPS =
                targetRPM * TICKS_PER_REV / 60.0;

        flywheelMotor.setVelocity(targetVelocityTPS);

        double currentVelocityTPS = flywheelMotor.getVelocity();

        double currentRPM =
                currentVelocityTPS * 60.0 / TICKS_PER_REV;

        double rpmError = targetRPM - currentRPM;

        double velocityError =
                targetVelocityTPS - currentVelocityTPS;

        // -----------------------------------------
        // INTAKE TOGGLE
        // -----------------------------------------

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

        // -----------------------------------------
        // BOOSTER VELOCITY CONTROL
        // -----------------------------------------

        double boosterTargetTPS =
                BOOSTER_TARGET_RPM * boosterTicksPerRev / 60.0;

        double boosterCurrentTPS = booster.getVelocity();

        double boosterCurrentRPM =
                boosterCurrentTPS * 60.0 / boosterTicksPerRev;

        if (gamepad1.right_trigger > 0.5) {
            booster.setVelocity(boosterTargetTPS);
        } else {
            booster.setPower(0);
        }

        // -----------------------------------------
        // TELEMETRY
        // -----------------------------------------

        telemetry.addLine("===== FLYWHEEL =====");

        telemetry.addData("Target RPM", "%.1f", targetRPM);
        telemetry.addData("Current RPM", "%.1f", currentRPM);
        telemetry.addData("RPM Error", "%.1f", rpmError);

        telemetry.addData("Target TPS", "%.2f", targetVelocityTPS);
        telemetry.addData("Current TPS", "%.2f", currentVelocityTPS);
        telemetry.addData("TPS Error", "%.2f", velocityError);

        telemetry.addLine("===== FLYWHEEL PIDF =====");

        telemetry.addData("P", "%.4f", P);
        telemetry.addData("I", "%.4f", I);
        telemetry.addData("D", "%.4f", D);
        telemetry.addData("F", "%.4f", F);
        telemetry.addData("Adjustment Step", "%.4f", step);

        telemetry.addLine("===== BOOSTER =====");

        telemetry.addData("Target RPM", "%.1f", BOOSTER_TARGET_RPM);
        telemetry.addData("Current RPM", "%.1f", boosterCurrentRPM);
        telemetry.addData("Target TPS", "%.2f", boosterTargetTPS);
        telemetry.addData("Current TPS", "%.2f", boosterCurrentTPS);
        telemetry.addData("Ticks/Rev", "%.2f", boosterTicksPerRev);
        telemetry.addData("Booster", gamepad1.right_trigger > 0.5 ? "ON" : "OFF");

        telemetry.addLine("===== MECHANISMS =====");

        telemetry.addData("Intake", intakeOn ? "ON" : "OFF");

        telemetry.addLine("===== CONTROLS =====");

        telemetry.addLine("Y/A: Increase/Decrease Flywheel Target RPM");
        telemetry.addLine("B: Cycle PIDF Adjustment Step");
        telemetry.addLine("D-pad Up/Down: Adjust Flywheel P");
        telemetry.addLine("D-pad Left/Right: Adjust Flywheel F");
        telemetry.addLine("Left Trigger: Toggle Intake");
        telemetry.addLine("Left Bumper: Reverse Intake");
        telemetry.addLine("Hold Right Trigger: Run Booster");

        telemetry.update();
    }

    @Override
    public void stop() {
        flywheelMotor.setPower(0);
        intake.setPower(0);
        booster.setPower(0);
    }
}