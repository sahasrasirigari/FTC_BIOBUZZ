
package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {

    // =========================================
    // DRIVETRAIN CONFIGURATION
    // =========================================

    public static final MecanumConfig drivetrainConfig =
            new MecanumConfig(c -> {

                // Motor hardware names
                c.frontLeftName.set("front_left");
                c.backLeftName.set("back_left");
                c.frontRightName.set("front_right");
                c.backRightName.set("back_right");

                // Motor directions
                c.frontLeftDirection.set(
                        DcMotorSimple.Direction.REVERSE);

                c.backLeftDirection.set(
                        DcMotorSimple.Direction.REVERSE);

                c.frontRightDirection.set(
                        DcMotorSimple.Direction.FORWARD);

                c.backRightDirection.set(
                        DcMotorSimple.Direction.FORWARD);

                // Brake mode
                c.manualBrakeMode.set(true);
            });


    // =========================================
    // PINPOINT LOCALIZER CONFIGURATION
    // =========================================

    public static final PinpointConfig localizerConfig =
            new PinpointConfig(c -> {

                // Hardware configuration name
                c.name.set("pinpoint");

                // Original offset values
                c.xPodOffset.set(0.5);
                c.yPodOffset.set(2.8);

                // Encoder directions
                c.xPodDirection.set(
                        GoBildaPinpointDriver.EncoderDirection.FORWARD);

                c.yPodDirection.set(
                        GoBildaPinpointDriver.EncoderDirection.FORWARD);
            });


    // =========================================
    // FORESIGHT CONFIGURATION
    // =========================================

    public static final ForesightConfig foresightConfig =
            new ForesightConfig(c -> {

                // Translational controllers
                Controller primaryTranslationalForward =
                        Controller.proportional(0.3);

                Controller secondaryTranslationalForward =
                        Controller.proportional(0.1);

                Controller primaryTranslationalLateral =
                        Controller.proportional(0.3);

                Controller secondaryTranslationalLateral =
                        Controller.proportional(0.1);

                c.forwardTranslational.set(
                        Controller.piecewise(
                                        secondaryTranslationalForward)
                                .put(2.5, primaryTranslationalForward));

                c.strafeTranslational.set(
                        Controller.piecewise(
                                        secondaryTranslationalLateral)
                                .put(2.5, primaryTranslationalLateral));


                // Coast and braking controllers
                c.coast.set(
                        Controller.proportionalFeedforward(
                                0.010978350889324107));

                c.brake.set(
                        Controller.proportionalFeedforward(
                                0.008731598255925491));


                // Heading controller
                c.headingFeedback.set(
                        Controller.proportional(
                                5.258721785960744));


                // Heading braking coefficients
                c.headingBrakeCoefficients.set(
                        Vector2D.cartesian(
                                0.05642143125655298,
                                0.0063829525363003695));


                // Linear braking coefficients
                c.linearBrakeCoefficients.set(
                        Matrix.diag(
                                0.10605894992901523,
                                0.08719146175596092));


                // Quadratic braking coefficients
                c.quadraticBrakeCoefficients.set(
                        Matrix.diag(
                                0.0014663966976606565,
                                0.0013837064502458813));


                // Maximum achievable velocities
                c.maxAchievableForwardVelocity.set(
                        72.72923108818539);

                c.maxAchievableStrafeVelocity.set(
                        52.34323936525474);


                // Natural deceleration
                c.naturalForwardDeceleration.set(
                        85.01144677379789);

                c.naturalStrafeDeceleration.set(
                        104.49787535782846);
            });


    // =========================================
    // CREATE FOLLOWER
    // =========================================

    public static Follower create(HardwareMap hardwareMap) {

        return new Follower(

                new PinpointLocalizer(
                        hardwareMap,
                        localizerConfig),

                new Mecanum(
                        hardwareMap,
                        drivetrainConfig),

                new Foresight(
                        foresightConfig)
        );
    }


    // =========================================
    // BACKWARD-COMPATIBLE FACTORY METHOD
    // =========================================

    public static Follower createFollower(HardwareMap hardwareMap) {

        return create(hardwareMap);
    }
}