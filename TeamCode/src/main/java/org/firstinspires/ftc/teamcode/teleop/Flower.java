package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

@TeleOp(name = "FlowerTest", group = "Testing")
public class Flower extends LinearOpMode {

    private CRServo flower;

    private static final double FLOWER_POWER = 1.0;

    @Override
    public void runOpMode() {

        flower = hardwareMap.get(CRServo.class, "flower");

        flower.setPower(0);

        telemetry.addLine("Flower Servo Initialized");
        telemetry.addLine("D-pad UP: Forward");
        telemetry.addLine("D-pad DOWN: Reverse");
        telemetry.addLine("Release: Stop");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.dpad_up && !gamepad1.dpad_down) {
                flower.setPower(FLOWER_POWER);
            }
            else if (gamepad1.dpad_down && !gamepad1.dpad_up) {
                flower.setPower(-FLOWER_POWER);
            }
            else {
                flower.setPower(0);
            }

            telemetry.addData(
                    "Flower",
                    gamepad1.dpad_up ? "FORWARD" :
                            gamepad1.dpad_down ? "REVERSE" : "STOPPED"
            );

            telemetry.update();
        }

        flower.setPower(0);
    }
}