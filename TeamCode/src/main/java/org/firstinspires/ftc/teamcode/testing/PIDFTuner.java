
package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "Flywheel PIDF Tuner", group = "Competition")
public class PIDFTuner extends OpMode {

    private DcMotorEx flywheelMotor;

    // =========================================
    // MOTOR / ENCODER CONFIGURATION
    // =========================================

    // Assumed encoder resolution
    private static final double TICKS_PER_REV = 28.0;

    // =========================================
    // TARGET VELOCITY PRESETS (RPM)
    // =========================================

    public double highRPM = 3300;
    public double lowRPM = 2000;

    double curTargetRPM = highRPM;

    // =========================================
    // INITIAL PIDF COEFFICIENTS
    // =========================================

    double F = 14.098;
    double P = 265;

    // =========================================
    // ADJUSTMENT STEP SIZES
    // =========================================

    double[] stepSizes = {
            10.0,
            1.0,
            0.1,
            0.001,
            0.0001
    };

    int stepIndex = 1;

    @Override
    public void init() {

        // =========================================
        // HARDWARE INITIALIZATION
        // =========================================

        flywheelMotor = hardwareMap.get(
                DcMotorEx.class, "flywheel"
        );

        // =========================================
        // FLYWHEEL CONFIGURATION
        // =========================================

        flywheelMotor.setDirection(
                DcMotorSimple.Direction.FORWARD
        );

        flywheelMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        // Initial PIDF coefficients
        PIDFCoefficients pidfCoefficients =
                new PIDFCoefficients(P, 0, 0, F);

        flywheelMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                pidfCoefficients
        );

        telemetry.addLine("Flywheel PIDF Tuner Initialized");
        telemetry.addData("Encoder Resolution", "%.0f ticks/rev",
                TICKS_PER_REV);
        telemetry.addLine("Waiting for START...");
        telemetry.update();
    }

    @Override
    public void loop() {

        // =========================================
        // TARGET VELOCITY SELECTION
        // =========================================

        if (gamepad1.yWasPressed()) {

            if (curTargetRPM == highRPM) {
                curTargetRPM = lowRPM;
            } else {
                curTargetRPM = highRPM;
            }
        }

        // =========================================
        // ADJUSTMENT STEP SIZE
        // =========================================

        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        // =========================================
        // F (FEEDFORWARD) ADJUSTMENT
        // =========================================

        if (gamepad1.dpadLeftWasPressed()) {
            F -= stepSizes[stepIndex];
        }

        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
        }

        // =========================================
        // P (PROPORTIONAL) ADJUSTMENT
        // =========================================

        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIndex];
        }

        if (gamepad1.dpadDownWasPressed()) {
            P -= stepSizes[stepIndex];
        }

        // =========================================
        // APPLY PIDF COEFFICIENTS
        // =========================================

        PIDFCoefficients pidfCoefficients =
                new PIDFCoefficients(P, 0, 0, F);

        flywheelMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                pidfCoefficients
        );

        // =========================================
        // RPM TO TICKS/SECOND CONVERSION
        // =========================================

        double targetVelocityTPS =
                curTargetRPM * TICKS_PER_REV / 60.0;

        // =========================================
        // FLYWHEEL VELOCITY CONTROL
        // =========================================

        flywheelMotor.setVelocity(targetVelocityTPS);

        // =========================================
        // VELOCITY MONITORING
        // =========================================

        double currentVelocityTPS = flywheelMotor.getVelocity();

        double currentRPM =
                currentVelocityTPS * 60.0 / TICKS_PER_REV;

        double errorRPM = curTargetRPM - currentRPM;

        double errorTPS = targetVelocityTPS - currentVelocityTPS;

        // =========================================
        // TELEMETRY
        // =========================================

        telemetry.addLine("===== FLYWHEEL PIDF TUNER =====");

        telemetry.addLine("--- VELOCITY ---");

        telemetry.addData(
                "Target RPM", "%.2f RPM", curTargetRPM
        );

        telemetry.addData(
                "Current RPM", "%.2f RPM", currentRPM
        );

        telemetry.addData(
                "RPM Error", "%.2f RPM", errorRPM
        );

        telemetry.addLine("-----------------------------");

        telemetry.addData(
                "Target Velocity", "%.2f TPS", targetVelocityTPS
        );

        telemetry.addData(
                "Current Velocity", "%.2f TPS", currentVelocityTPS
        );

        telemetry.addData(
                "TPS Error", "%.2f TPS", errorTPS
        );

        telemetry.addLine("-----------------------------");

        telemetry.addLine("--- PIDF COEFFICIENTS ---");

        telemetry.addData(
                "Tuning P", "%.4f", P
        );

        telemetry.addData(
                "Tuning F", "%.4f", F
        );

        telemetry.addData(
                "Tuning I", "0.0000"
        );

        telemetry.addData(
                "Tuning D", "0.0000"
        );

        telemetry.addData(
                "Step Size", "%.5f", stepSizes[stepIndex]
        );

        telemetry.addLine("-----------------------------");

        telemetry.addData(
                "Target Preset",
                curTargetRPM == highRPM ? "HIGH" : "LOW"
        );

        telemetry.addData(
                "Encoder Resolution", "%.0f ticks/rev",
                TICKS_PER_REV
        );

        telemetry.addLine("-----------------------------");

        telemetry.addLine("Y: Switch Target RPM");
        telemetry.addLine("B: Change Adjustment Step");
        telemetry.addLine("D-Pad L/R: Adjust F");
        telemetry.addLine("D-Pad U/D: Adjust P");

        telemetry.update();
    }

    @Override
    public void stop() {

        flywheelMotor.setPower(0);
    }
}