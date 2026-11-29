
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
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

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

                c.name.set("pinpoint");

                c.podType.set(
                        GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
                );

                // Pod offsets (inches)
                c.xPodOffset.set(6.1);
                c.yPodOffset.set(-5.75);

                // Encoder directions
                c.xPodDirection.set(
                        GoBildaPinpointDriver.EncoderDirection.REVERSED
                );

                c.yPodDirection.set(
                        GoBildaPinpointDriver.EncoderDirection.FORWARD
                );

                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
            });


    // =========================================
    // FORESIGHT CONFIGURATION
    // =========================================
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.34816309007761004);
                Controller secondaryTranslationalForward = Controller.proportional(0.1286369586945726);
                Controller primaryTranslationalLateral = Controller.proportional(0.6714293661630777);
                Controller secondaryTranslationalLateral = Controller.proportional(0.24807520987417062);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013045141655114906));
                c.brake.set(Controller.proportionalFeedforward(0.01108837040684767));

                c.headingFeedback.set(Controller.proportional(6.012434897517179));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05155457868174473, 0.00431982726003262));

                c.linearBrakeCoefficients.set(Matrix.diag(0.012637093114200255, 0.030409264610592214));
                c.quadraticBrakeCoefficients.set(Matrix.diag(-2.4939920372857032E-5, -3.0521733075134937E-4));

                c.maxAchievableForwardVelocity.set(76.8544061467121); //actual number is 76.8544061467121
                c.maxAchievableStrafeVelocity.set(63.0118123314531); //actual number is 63.0118123314531
                c.naturalForwardDeceleration.set(24.930245735773177);
                c.naturalStrafeDeceleration.set(75.49249306321586);
            }
    );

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