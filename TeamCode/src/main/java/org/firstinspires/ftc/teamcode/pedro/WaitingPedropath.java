package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.Servo;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.curve;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.List;

@Autonomous(name = "WaitingBluePedropath", group = "Pedro Pathing")
public class WaitingPedropath extends OpMode {

    // =====================================================
    // FOLLOWER AND AUTONOMOUS VARIABLES
    // =====================================================

    private Follower follower;
    private AutoPaths paths;
    private DcMotorEx intake;
    private DcMotorEx flywheel;
    private DcMotorEx booster;
    private DcMotor turret;
    private Limelight3A limelight;

    //===================================================================================
    private Servo flower;
    private static final double FLOWER_DOWN = 0.2;
    private static final double FLOWER_UP = 0.5;
    //===================================================================================
    private final ElapsedTime shootTimer = new ElapsedTime();
    private boolean shootTimerStarted = false;
    //===================================================================================
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    private static final double FLYWHEEL_TARGET_RPM = 2800.0;
    private static final double FLYWHEEL_TARGET_TPS =
            FLYWHEEL_TARGET_RPM * FLYWHEEL_TICKS_PER_REV / 60.0;
    //==============================
    private static final double FLYWHEEL_P = 170.0;
    private static final double FLYWHEEL_I = 0.0;
    private static final double FLYWHEEL_D = 0.0;
    private static final double FLYWHEEL_F = 12.7;
    //===================================================================================
    private static final double TURRET_POWER = 1.0;
    private static final double MOTOR_TICKS_PER_REV = 384.5;
    private static final double TURRET_GEAR_RATIO = 2.75;
    private static final double TURRET_TICKS_PER_REV =
            MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO;
    private static final double TURRET_ANGLE_SIGN = 1.0;
    private boolean turretWasMoving = false;
    //===================================================================================
    private static final int APRILTAG_PIPELINE = 0;
    private static final int[] CLUSTER_IDS = {30, 31, 32, 33, 34, 35, 36, 37};
    private static final double LIMELIGHT_KP = 0.02;
    private static final double LIMELIGHT_MIN_POWER = 0.12;
    private static final double LIMELIGHT_MAX_POWER = 0.4;
    private static final double AIM_TOLERANCE_DEG = 1.0;
    //===================================================================================
    private double intakeVelocity = -0.8;
    private int ballsShot = 0;
    //===================================================================================
    private PathState pathState = PathState.SHOOT_SEQUENCE_ONE;
    private boolean pathStarted = false;
    //===================================================================================
    private boolean limelightLostAfterFirstShoot = true;
    private boolean limelightLostAfterSecondShoot = false;

    //===================================================================================
    private boolean route2Used = false;

    // =====================================================
    // POSE FACTORY
    // =====================================================

    private final PoseFactory p = PoseFactory.radians();

    private final Pose startPose =
            p.of(83.2087, 133.3977, 4.71);

    private final Pose turnPosStart =
            p.of(119.4736, 96.1044, 0.0);

    private final Pose pickUpBallsFlower =
            p.of(129.0, 95.1044, 0.0);

    private final Pose moveToShootPoseTwo =
            p.of(119.4736, 34.5, 0.0);

    private final Pose moveToShootPoseTwoControl =
            p.of(97.93,45.69,0);

    private final Pose shootPoseTwo =
            p.of(78.7766, 7.84, 1.57);

    private final Pose turnPoseTwo =
            p.of(95.114, 23.557, 4.71);

    private final Pose moveToFlowerTwo =
            p.of(95.114, 14.84,4.71); //stop before going into flower two

    private final Pose pickUpBallsFlowerTwo =
            p.of(95.114, 10.84, 4.71); //check these coordinates

    private final Pose turnPoseFour =
            p.of(127.75, 28.75, 4.71); //check these coordinates

    /*private final Pose loadingZonePose =
            p.of(-111.11, -68.79, 1.64);

    private final Pose pickUpBallsLoading =
            p.of(-118.33, -99.07, 1.56);

    private final Pose turnPoseFive =
            p.of(-137.81, -93.06, 3.14);*/



    // =====================================================
    // ALTERNATE LIMELIGHT POSITIONS
    // =====================================================

    private final Pose turnPoseLoading =
            p.of(-81.23, -125.11, 0.08);

    private final Pose startShootPose =
            p.of(-114, -114, 0.08);

    // =====================================================
    // STATE MACHINE
    // =====================================================

    public enum PathState {

        WAIT_FOR_TAGS,

        SHOOT_SEQUENCE_ONE,
        AIM_TO_TAGS,
        SHOOT_SEQUENCE_TWO,

        DRIVE_SHOOTPOSETWO_TURNPOSETWO,
        DRIVE_TURNPOSETWO_MOVETOFLOWERTWO,
        DRIVE_MOVETOFLOWERTWO_PICKUPBALLSFLOWERTWO,
        DRIVE_PICKUPBALLSFLOWERTWO_TURNPOSETWO,
        DRIVE_TURNPOSETWO_SHOOTPOSETWO,
        DRIVE_SHOOTPOSETWO_TURNPOSEFOUR,

        FINISHED
    }

    // =====================================================
    // PATH CONSTRUCTION
    // =====================================================

    private Path makePath(Pose start, Pose end) {
        return line(start, end)
                .linear(start.heading(), end.heading());
    }
    private Path makeCurvePath(Pose start, Pose control, Pose end) {
        return curve(start, control, end)
                .linear(start.heading(), end.heading());
    }

    // =====================================================
    // AUTONOMOUS PATHS
    // =====================================================

    private class AutoPaths {

        // Route 1
        final Path driveStartPosTurnPosStart;
        final Path driveTurnPosStartPickUpBallsFlower;
        final Path drivePickUpBallsFlowerTurnPosStart;
        final Path driveTurnPosStartMoveToShootPoseTwo;
        final Path driveMoveToShootPoseTwoShootPoseTwo;
        final Path driveShootPoseTwoTurnPosTwo;
        final Path driveTurnPosTwoMoveToFlowerTwo;
        final Path driveMoveToFlowerTwoPickUpBallsFlowerTwo;
        final Path drivePickUpBallsFlowerTwoTurnPoseTwo;
        final Path driveTurnPoseTwoShootPoseTwo;
        final Path driveShootPoseTwoTurnPoseFour;
        /*final Path driveTurnPosFourLoadingZonePose;
        final Path driveLoadingZonePosePickUpBallsLoading;
        final Path drivePickUpBallsLoadingTurnPosFive;
        final Path driveTurnPoseFiveStartPos;*/

        // Route 2
        final Path driveStartPosTurnPosLoading;
        final Path driveTurnPosLoadingStartShootPose;
        final Path driveStartShootPoseTurnPosLoading;
        final Path driveTurnPosLoadingStartPos;

        // Route 3
        final Path driveTurnPosStartStartPos;

        AutoPaths() {

            // =============================================
            // ROUTE 1
            // =============================================

            driveStartPosTurnPosStart =
                    makePath(startPose, turnPosStart);

            driveTurnPosStartPickUpBallsFlower =
                    makePath(turnPosStart, pickUpBallsFlower);

            drivePickUpBallsFlowerTurnPosStart =
                    makePath(pickUpBallsFlower, turnPosStart);

            driveTurnPosStartMoveToShootPoseTwo =
                    makePath(turnPosStart, moveToShootPoseTwo);

            driveMoveToShootPoseTwoShootPoseTwo =
                    makeCurvePath(moveToShootPoseTwo, moveToShootPoseTwoControl, shootPoseTwo);

            driveShootPoseTwoTurnPosTwo =
                    makePath(shootPoseTwo, turnPoseTwo);

            driveTurnPosTwoMoveToFlowerTwo =
                    makePath(turnPoseTwo, moveToFlowerTwo);

            driveMoveToFlowerTwoPickUpBallsFlowerTwo =
                    makePath(moveToFlowerTwo, pickUpBallsFlowerTwo);

            drivePickUpBallsFlowerTwoTurnPoseTwo =
                    makePath(pickUpBallsFlowerTwo, turnPoseTwo);

            driveTurnPoseTwoShootPoseTwo =
                    makePath(turnPoseTwo, shootPoseTwo);

            driveShootPoseTwoTurnPoseFour =
                    makePath(shootPoseTwo, turnPoseFour);

            /*driveTurnPosFourLoadingZonePose =
                    makePath(turnPoseFour, loadingZonePose);

            driveLoadingZonePosePickUpBallsLoading =
                    makePath(loadingZonePose, pickUpBallsLoading);

            drivePickUpBallsLoadingTurnPosFive =
                    makePath(pickUpBallsLoading, turnPoseFive);

            driveTurnPoseFiveStartPos =
                    makePath(turnPoseFive, startPose);*/

            // =============================================
            // ROUTE 2
            // =============================================

            driveStartPosTurnPosLoading =
                    makePath(startPose, turnPoseLoading);

            driveTurnPosLoadingStartShootPose =
                    makePath(turnPoseLoading, startShootPose);

            driveStartShootPoseTurnPosLoading =
                    makePath(startShootPose, turnPoseLoading);

            driveTurnPosLoadingStartPos =
                    makePath(turnPoseLoading, startPose);

            // =============================================
            // ROUTE 3
            // =============================================

            driveTurnPosStartStartPos =
                    makePath(turnPosStart, startPose);
        }
    }

    // =====================================================
    // INITIALIZATION
    // =====================================================

    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        flower = hardwareMap.get(Servo.class, "flower");
        flower.setPosition(FLOWER_UP);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        booster = hardwareMap.get(DcMotorEx.class, "booster");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        turret = hardwareMap.get(DcMotor.class, "turret");

        flywheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients flywheelPIDF = new PIDFCoefficients(
                FLYWHEEL_P,
                FLYWHEEL_I,
                FLYWHEEL_D,
                FLYWHEEL_F);

        flywheel.setPIDFCoefficients(
                DcMotorEx.RunMode.RUN_USING_ENCODER,
                flywheelPIDF);

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.setPollRateHz(100);
        limelight.start();

        paths = new AutoPaths();

        follower.setPose(shootPoseTwo);

        setPathState(PathState.WAIT_FOR_TAGS);

        telemetry.addLine("Pedro Pathing Ready");
        telemetry.addLine("Autonomous: Main Path");
        telemetry.addData("Start X", "%.2f", startPose.x());
        telemetry.addData("Start Y", "%.2f", startPose.y());
        telemetry.addData("Start Heading", "%.1f degrees", Math.toDegrees(startPose.heading()));
        telemetry.addLine("Press PLAY to run");
        telemetry.update();
    }

    // =====================================================
    // START
    // =====================================================

    @Override
    public void start() {

        Pose p = follower.pose();
        telemetry.addData("START X", p.x());
        telemetry.addData("START Y", p.y());

        flower.setPosition(FLOWER_UP);
        setPathState(PathState.WAIT_FOR_TAGS);
    }

    // =====================================================
    // MAIN LOOP
    // =====================================================

    @Override
    public void loop() {

        intake.setPower(-1.0);
        flywheel.setVelocity(FLYWHEEL_TARGET_TPS);

        if (follower == null || paths == null) {
            return;}
        follower.update();
        statePathUpdate();
        Pose currentPose = follower.pose();


        telemetry.addData("X", "%.2f", currentPose.x());
        telemetry.addData("Y", "%.2f", currentPose.y());
        telemetry.addData("Heading", "%.1f degrees", Math.toDegrees(currentPose.heading()));
        telemetry.addData("Current State", pathState);
        telemetry.addData("Turret Power", TURRET_POWER);
        telemetry.addData("Flywheel Actual", flywheel.getVelocity());
        telemetry.addData("Flywheel Target", FLYWHEEL_TARGET_TPS);
        telemetry.addData("Flywheel Error", FLYWHEEL_TARGET_TPS - flywheel.getVelocity());
        telemetry.addData("Following", follower.following());
        telemetry.addData("Busy", follower.isBusy());
        telemetry.addData("Path Started", pathStarted);
        telemetry.addData("Route 2 Used", route2Used);
        telemetry.addData("Status", follower.isBusy() ? "FOLLOWING PATH" : "PATH COMPLETE");
        telemetry.update();
    }

    // =====================================================
    // SET PATH STATE
    // =====================================================

    public void setPathState(PathState newState) {

        pathState = newState;
        pathStarted = false;

        if (newState == PathState.SHOOT_SEQUENCE_ONE ||
                newState == PathState.SHOOT_SEQUENCE_TWO) {

        }
    }

    // =====================================================
    // FOLLOW PATH
    // =====================================================

    private boolean followPath(Path path) {

        if (!pathStarted) {

            follower.follow(path);

            pathStarted = true;

            return false;
        }

        return !follower.isBusy();
    }

    // =====================================================
    // RUN INTAKE FOR THREE SECONDS
    // =====================================================

    private boolean runIntakeForThreeSeconds() {

        if (!shootTimerStarted) {
            shootTimer.reset();
            shootTimerStarted = true;
        }

        intake.setPower(-1.0);

        if (shootTimer.seconds() >= 1.5) {
            shootTimerStarted = false;
            return true;
        }

        return false;
    }

    // =====================================================
    // RUN BOOSTER FOR THREE SECONDS
    // =====================================================

    private boolean runBoosterForThreeSeconds() {

        if (!shootTimerStarted) {
            shootTimer.reset();
            shootTimerStarted = true;
        }

        booster.setPower(1.0);

        if (shootTimer.seconds() >= 4.0) {
            booster.setPower(0);
            shootTimerStarted = false;
            return true;
        }

        return false;
    }

    // =====================================================
    // LIMELIGHT JUST SEES TAGS
    // =====================================================
    private boolean limelightSeesTags() {

        LLResult result =
                limelight.getLatestResult();

        if (result == null)
            return false;

        if (!result.isValid())
            return false;

        List<LLResultTypes.FiducialResult>
                tags =
                result.getFiducialResults();

        return tags != null
                && !tags.isEmpty();
    }

    // =====================================================
    // LIMELIGHT STATUS
    // =====================================================

    public void setLimelightLostAfterFirstShoot(boolean lost) {
        limelightLostAfterFirstShoot = lost;
    }

    public void setLimelightLostAfterSecondShoot(boolean lost) {
        limelightLostAfterSecondShoot = lost;
    }

    // =====================================================
    // LIMELIGHT FUNCTIONS
    // =====================================================

    /*private boolean isClusterTag(int id) {
        for (int tag : CLUSTER_IDS) {
            if (tag == id) {
                return true;
            }
        }
        return false;
    }*/

    // =====================================================
    // LIMELIGHT AIMING FUNCTION
    // =====================================================

    private boolean aimTurretAtTags() {

        LLResult result =
                limelight.getLatestResult();

        if (result == null ||
                !result.isValid()) {

            turret.setPower(0);
            return false;
        }

        List<LLResultTypes.FiducialResult>
                tags =
                result.getFiducialResults();

        if (tags == null ||
                tags.isEmpty()) {

            turret.setPower(0);
            return false;
        }

        LLResultTypes.FiducialResult tag =
                tags.get(0);

        double tx =
                tag.getTargetXDegrees();

        telemetry.addData(
                "Tag TX",
                tx);

        if (Math.abs(tx) <
                AIM_TOLERANCE_DEG) {

            turret.setPower(0);

            return true;
        }

        double power =
                LIMELIGHT_KP * tx;

        if (Math.abs(power)
                < LIMELIGHT_MIN_POWER) {

            power =
                    Math.signum(power)
                            * LIMELIGHT_MIN_POWER;
        }

        power =
                Math.max(
                        -LIMELIGHT_MAX_POWER,
                        Math.min(
                                LIMELIGHT_MAX_POWER,
                                power
                        )
                );

        turret.setPower(-power);

        return false;
    }

    // =====================================================
    // AUTONOMOUS STATE MACHINE
    // =====================================================

    public void statePathUpdate() {

        switch (pathState) {

            case WAIT_FOR_TAGS:

                flower.setPosition(FLOWER_UP);

                if (aimTurretAtTags()) {

                    shootTimerStarted = false;

                    setPathState(
                            PathState.SHOOT_SEQUENCE_ONE
                    );
                }

                break;

            case SHOOT_SEQUENCE_ONE:

                flower.setPosition(FLOWER_UP);

                if (!shootTimerStarted) {

                    shootTimer.reset();
                    shootTimerStarted = true;
                }

                if (shootTimer.seconds() >= 1.0) {

                    booster.setPower(1.0);
                }

                if (shootTimer.seconds() >= 4.0) {

                    booster.setPower(0);

                    shootTimerStarted = false;

                    setPathState(
                            PathState.DRIVE_SHOOTPOSETWO_TURNPOSETWO
                    );
                }

                break;

            case DRIVE_SHOOTPOSETWO_TURNPOSETWO:

                flower.setPosition(FLOWER_DOWN);

                if (followPath(paths.driveShootPoseTwoTurnPosTwo)) {

                    setPathState(
                            PathState.DRIVE_TURNPOSETWO_MOVETOFLOWERTWO
                    );
                }

                break;

            case DRIVE_TURNPOSETWO_MOVETOFLOWERTWO:

                flower.setPosition(FLOWER_DOWN);

                if (followPath(paths.driveTurnPosTwoMoveToFlowerTwo)) {

                    setPathState(
                            PathState.DRIVE_MOVETOFLOWERTWO_PICKUPBALLSFLOWERTWO
                    );
                }

                break;

            case DRIVE_MOVETOFLOWERTWO_PICKUPBALLSFLOWERTWO:

                flower.setPosition(FLOWER_DOWN);

                if (followPath(paths.driveMoveToFlowerTwoPickUpBallsFlowerTwo)) {

                    if (runIntakeForThreeSeconds()) {

                        setPathState(
                                PathState.DRIVE_PICKUPBALLSFLOWERTWO_TURNPOSETWO
                        );
                    }
                }

                break;

            case DRIVE_PICKUPBALLSFLOWERTWO_TURNPOSETWO:

                flower.setPosition(FLOWER_DOWN);

                if (followPath(paths.drivePickUpBallsFlowerTwoTurnPoseTwo)) {

                    setPathState(
                            PathState.DRIVE_TURNPOSETWO_SHOOTPOSETWO
                    );
                }

                break;

            case DRIVE_TURNPOSETWO_SHOOTPOSETWO:

                flower.setPosition(FLOWER_UP);

                if (followPath(paths.driveTurnPoseTwoShootPoseTwo)) {

                    shootTimerStarted = false;

                    setPathState(
                            PathState.SHOOT_SEQUENCE_TWO
                    );
                }

                break;

            case AIM_TO_TAGS:

                flower.setPosition(FLOWER_UP);

                if (!shootTimerStarted) {

                    shootTimer.reset();
                    shootTimerStarted = true;
                }

                // Aim successfully OR timeout after 4 sec
                if (aimTurretAtTags()
                        || shootTimer.seconds() >= 4.0) {

                    shootTimerStarted = false;

                    setPathState(
                            PathState.SHOOT_SEQUENCE_TWO
                    );
                }

                break;

            case SHOOT_SEQUENCE_TWO:

                flower.setPosition(FLOWER_UP);

                    if (!shootTimerStarted) {

                        shootTimer.reset();
                        shootTimerStarted = true;
                    }

                    if (shootTimer.seconds() >= 1.0) {

                        booster.setPower(1.0);
                    }

                    if (shootTimer.seconds() >= 4.0) {

                        booster.setPower(0);

                        shootTimerStarted = false;

                        setPathState(
                                PathState.DRIVE_SHOOTPOSETWO_TURNPOSEFOUR
                        );
                    }

                break;

            case DRIVE_SHOOTPOSETWO_TURNPOSEFOUR:

                flower.setPosition(FLOWER_UP);

                if (followPath(paths.driveShootPoseTwoTurnPoseFour)) {

                    setPathState(
                            PathState.FINISHED
                    );
                }

                break;

            case FINISHED:

                follower.stop();
                booster.setPower(0);
                intake.setPower(0);

                break;

        }
    }
}
