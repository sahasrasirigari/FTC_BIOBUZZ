
package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

@Autonomous(name = "Main Path", group = "Pedro Pathing")
public class MainPathAuto extends OpMode {

    private Follower follower;
    private AutoPaths paths;

    private final PoseFactory p = PoseFactory.radians();

    private final Pose startPose =
            p.of(56.000, 8.000, Math.toRadians(90));

    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        follower.setPose(startPose);

        paths = new AutoPaths();

        telemetry.addLine("Pedro Pathing Ready");
        telemetry.addLine("Autonomous: Main Path");
        telemetry.addData("Start X", "%.2f", startPose.x());
        telemetry.addData("Start Y", "%.2f", startPose.y());
        telemetry.addData(
                "Start Heading",
                "%.1f degrees",
                Math.toDegrees(startPose.heading())
        );

        telemetry.addLine("Press PLAY to run");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.follow(paths.mainPath);
    }

    @Override
    public void loop() {

        follower.update();

        Pose currentPose = follower.pose();

        telemetry.addData("X", "%.2f", currentPose.x());
        telemetry.addData("Y", "%.2f", currentPose.y());
        telemetry.addData(
                "Heading",
                "%.1f degrees",
                Math.toDegrees(currentPose.heading())
        );

        telemetry.addData("Following", follower.following());
        telemetry.addData("Busy", follower.isBusy());

        telemetry.addData(
                "Status",
                follower.following()
                        ? "FOLLOWING PATH"
                        : "PATH COMPLETE"
        );

        telemetry.update();
    }

    // =========================================================
    // AUTONOMOUS PATH
    // =========================================================

    public class AutoPaths {

        public final Path mainPath;

        public AutoPaths() {

            // Segment 1
            Pose s1 = p.of(56.000, 8.000, Math.toRadians(90));
            Pose c1 = p.of(96.702, 9.905, 0);
            Pose e1 = p.of(97.586, 34.155, 0);

            Path segment1 = curve(s1, c1, e1)
                    .linear(s1, e1);

            // Segment 2
            Pose s2 = p.of(97.586, 34.155, 0);
            Pose e2 = p.of(127.002, 34.667, 0);

            Path segment2 = line(s2, e2)
                    .linear(s2, e2);

            // Segment 3
            Pose s3 = p.of(127.002, 34.667, 0);
            Pose c3 = p.of(91.824, 40.141, 0);
            Pose e3 = p.of(95.534, 59.423, 0);

            Path segment3 = curve(s3, c3, e3)
                    .linear(s3, e3);

            // Segment 4
            // Default heading follows the path tangent.
            Pose s4 = p.of(95.534, 59.423, 0);
            Pose e4 = p.of(128.082, 58.796, 0);

            Path segment4 = line(s4, e4);

            // Segment 5
            Pose s5 = p.of(128.082, 58.796, 0);
            Pose c5 = p.of(98.904, 66.259, 0);
            Pose e5 = p.of(94.659, 81.972, 0);

            Path segment5 = curve(s5, c5, e5)
                    .linear(s5, e5);

            // Segment 6
            Pose s6 = p.of(94.659, 81.972, 0);
            Pose e6 = p.of(128.912, 81.745, 0);

            Path segment6 = line(s6, e6)
                    .linear(s6, e6);

            // Segment 7
            Pose s7 = p.of(128.912, 81.745, 0);
            Pose e7 = p.of(83.092, 82.248, Math.toRadians(45));

            Path segment7 = line(s7, e7)
                    .linear(s7, e7);

            // Segment 8
            Pose s8 = p.of(83.092, 82.248, Math.toRadians(0));
            Pose c8 = p.of(8.902, 63.245, 0);
            Pose e8 = p.of(71.188, 22.967, Math.toRadians(90));

            Path segment8 = curve(s8, c8, e8)
                    .linear(s8, e8);

            // Combine all eight segments.
            mainPath = path(
                    segment1,
                    segment2,
                    segment3,
                    segment4,
                    segment5,
                    segment6,
                    segment7,
                    segment8
            );
        }
    }
}