
package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import static com.pedropathing.api.Paths.line;

@TeleOp(name = "Pedro Path TeleOp", group = "TeleOp")
public class PathTeleOp extends OpMode {

    private Follower follower;

    private final PoseFactory p = PoseFactory.radians();

    private final Pose startPose =
            p.of(72, 72, 0);

    private final Pose targetPose =
            p.of(112, 42, 0);

    private boolean lastA = false;
    private boolean lastLeftBumper = false;

    private boolean pathRunning = false;
    private boolean speedToggle = false;

    @Override
    public void init() {

        // Create Pedro follower.
        follower = Constants.createFollower(hardwareMap);

        // Set initial localization.
        follower.setPose(startPose);

        telemetry.addLine("Pedro Path TeleOp Ready");
        telemetry.addLine("");
        telemetry.addLine("Left Stick = Field-Centric Drive");
        telemetry.addLine("Right Stick X = Rotate");
        telemetry.addLine("A = Go to Target");
        telemetry.addLine("Left Bumper = Toggle Speed");
        telemetry.addLine("");

        telemetry.addData("Start X", startPose.x());
        telemetry.addData("Start Y", startPose.y());
        telemetry.addData("Target X", targetPose.x());
        telemetry.addData("Target Y", targetPose.y());

        telemetry.update();
    }

    @Override
    public void loop() {

        // =====================================================
        // SPEED TOGGLE
        // =====================================================

        boolean leftBumperNow = gamepad1.left_bumper;

        if (leftBumperNow && !lastLeftBumper) {
            speedToggle = !speedToggle;
        }

        lastLeftBumper = leftBumperNow;

        double speedMultiplier = speedToggle ? 1.0 : 0.5;

        // =====================================================
        // A BUTTON: FOLLOW PATH TO TARGET
        // =====================================================

        boolean aNow = gamepad1.a;

        if (aNow && !lastA && !pathRunning) {

            // Use the robot's current localized position.
            Pose currentPose = follower.pose();

            // Construct a path from current position to target.
            Path pathToTarget = line(
                    currentPose,
                    targetPose
            ).linear(
                    currentPose,
                    targetPose
            );

            follower.follow(pathToTarget);

            pathRunning = true;
        }

        lastA = aNow;

        // =====================================================
        // PATH FOLLOWING
        // =====================================================

        if (pathRunning) {

            // Pedro controls the drivetrain.
            follower.update();

            // Check whether Pedro has finished following.
            if (!follower.following()) {

                pathRunning = false;

                // Return follower to idle before manual driving.
                follower.stop();
            }

        } else {

            // =================================================
            // FIELD-CENTRIC MANUAL DRIVE
            // =================================================

            double forward =
                    -gamepad1.left_stick_y * speedMultiplier;

            double lateral =
                    gamepad1.left_stick_x * speedMultiplier;

            double turn =
                    gamepad1.right_stick_x * speedMultiplier;

            DrivePowers powers = ManualDrive.fieldCentric(
                    forward,
                    lateral,
                    turn,
                    follower.pose().heading()
            );

            follower.manual(powers);

            follower.update();
        }

        // =====================================================
        // TELEMETRY
        // =====================================================

        Pose currentPose = follower.pose();

        telemetry.addData("X", "%.2f", currentPose.x());
        telemetry.addData("Y", "%.2f", currentPose.y());

        telemetry.addData(
                "Heading",
                "%.1f degrees",
                Math.toDegrees(currentPose.heading())
        );

        telemetry.addData(
                "Mode",
                pathRunning ? "FOLLOWING PATH" : "MANUAL"
        );

        telemetry.addData(
                "Speed",
                speedToggle ? "FAST (100%)" : "SLOW (50%)"
        );

        telemetry.addData(
                "Target",
                "(112, 42)"
        );

        telemetry.update();
    }
}