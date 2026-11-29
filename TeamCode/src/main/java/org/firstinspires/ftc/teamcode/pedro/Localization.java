/*package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Localization Test")
public class Localization extends OpMode {

    private Follower follower;

    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        follower.setPose(
                new Pose(70.75, 70.75, 0)
        );
    }

    @Override
    public void loop() {

        follower.update();

        Pose pose = follower.pose();

        telemetry.addData("X", "%.2f", pose.x());
        telemetry.addData("Y", "%.2f", pose.y());
        telemetry.addData("Heading", "%.1f", pose.heading());

        telemetry.update();
    }
}*/