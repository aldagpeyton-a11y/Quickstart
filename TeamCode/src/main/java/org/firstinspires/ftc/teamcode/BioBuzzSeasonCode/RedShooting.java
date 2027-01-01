package org.firstinspires.ftc.teamcode.BioBuzzSeasonCode;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Mechanisms.PedropathingFunction;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "RedShooting")
public class RedShooting extends OpMode {
    private Follower follower;
    private ElapsedTime pathTimer, opModeTimer;
    private FlyWheelFunction flywheel; // Replaced DcMotor Fly_W
    private Servo Stopper;
    private DcMotor Intake;
    private Servo Flower_A;
    private TurretFunction turret = new TurretFunction();

    // --------- shooting sequence set up -------------
    public boolean shotsTriggered = false;

    public enum PathState {
        SHOOT_PRELOAD,
        DRIVE_STARTPOS_FLOWER1,
        INTAKE_FLOWER_1,
        DRIVE_FLOWER1_BACKWARDS,
        DRIVE_BACKWARDS_SHOOTPOS2,
        SHOOT_LOAD_2,
        DRIVE_SHOOTPOS2_PREFLOWER2,
        DRIVE_PREFLOWER2_FLOWER2,
        INTAKE_FLOWER_2,
        DRIVE_FLOWER2_SHOOTPOS2,
        SHOOT_LOAD_3,
        DRIVE_SHOOTPOS2_GARDEN,
        INTAKE_GARDEN,
        DRIVE_GARDEN_PARK
    }

    // Servo constants
    private double stopper_block = 0;
    private double stopper_open = 0.5;
    private double intake_flower_armPos = 0.03;
    private double intake_nectorBlocker_armPos = 0.405;

    // paths\positions
    PathState pathState;

    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPos        = p.of(55.3746150797935, 7.543121270797912, 90);
    private final Pose flower1Pos      = p.of(14.309518977026165, 47.27012871018599, 180);
    private final Pose backwards       = p.of(15.706874904920113, 46.64722569144548, 180);
    private final Pose shootPos2       = p.of(60.50335731698041, 131.48661413144825, 270);
    private final Pose preFlower2      = p.of(56.94809178491334, 124.61308160139687, 90);
    private final Pose flower2         = p.of(46.75629225687766, 130.9738697071171, 90);
    private final Pose garden          = p.of(8.83334779978997, 7.539185490440447, 180);
    private final Pose park            = p.of(8.35930733225454, 93.33985912380503, 180);
    private final Pose shootPos1       = p.of(56, 8, 90);
    private final Pose gettingBall4Pos = p.of(37.24036697247705, 59.52293577981652, 180);

    private Path driveStartPosFlower1, driveFlower1Backwards, driveBackwardsShootPos2, driveShootPos2PreFlower2,
            drivePreFlower2Flower2, driveFlower2ShootPos2, driveShootPos2Garden, driveGardenPark;

    private void buildPaths() {
        driveStartPosFlower1 = line(startPos, flower1Pos)
                .linear(startPos, flower1Pos);

        driveFlower1Backwards = line(flower1Pos, backwards)
                .linear(flower1Pos, backwards);

        driveBackwardsShootPos2 = line(backwards, shootPos2)
                .linear(backwards, shootPos2);

        driveShootPos2PreFlower2 = line(shootPos2, preFlower2)
                .linear(shootPos2, preFlower2);

        drivePreFlower2Flower2 = line(preFlower2, flower2)
                .linear(preFlower2, flower2);

        driveFlower2ShootPos2 = line(flower2, shootPos2)
                .linear(flower2, shootPos2);

        driveShootPos2Garden = line(shootPos2, garden)
                .linear(shootPos2, garden);

        driveGardenPark = line(garden, park)
                .linear(garden, park);
    }

    public void statePathUpdate() {
        switch (pathState) {
            case SHOOT_PRELOAD:
                if (!follower.isBusy() && pathTimer.seconds() > 3) {
                    Stopper.setPosition(stopper_open);
                    Intake.setPower(1);
                    Flower_A.setPosition(intake_flower_armPos);
                    if (pathTimer.seconds() > 6.5) {
                        Stopper.setPosition(stopper_block);
                        Intake.setPower(0);
                        follower.follow(driveStartPosFlower1);
                        setPathState(PathState.DRIVE_STARTPOS_FLOWER1);
                    }
                }
                break;

            case DRIVE_STARTPOS_FLOWER1:
                if (!follower.isBusy()) {
                    pathTimer.reset();
                    Intake.setPower(1);
                    setPathState(PathState.INTAKE_FLOWER_1);
                }
                break;

            case INTAKE_FLOWER_1:
                Intake.setPower(1);
                if (pathTimer.seconds() > 2) {
                    Intake.setPower(0);
                    follower.follow(driveFlower1Backwards);
                    setPathState(PathState.DRIVE_FLOWER1_BACKWARDS);
                }
                break;

            case DRIVE_FLOWER1_BACKWARDS:
                if (!follower.isBusy()) {
                    follower.follow(driveBackwardsShootPos2);
                    Intake.setPower(0);
                    setPathState(PathState.DRIVE_BACKWARDS_SHOOTPOS2);
                }
                break;

            case DRIVE_BACKWARDS_SHOOTPOS2:
                Stopper.setPosition(stopper_open);
                if (!follower.isBusy()) {
                    setPathState(PathState.SHOOT_LOAD_2);
                    pathTimer.reset();
                }
                break;

            case SHOOT_LOAD_2:
                Intake.setPower(1);
                if (pathTimer.seconds() > 2) {
                    Intake.setPower(1);
                    Stopper.setPosition(stopper_open);
                    follower.follow(driveShootPos2PreFlower2);
                    setPathState(PathState.DRIVE_SHOOTPOS2_PREFLOWER2);
                }
                break;

            case DRIVE_SHOOTPOS2_PREFLOWER2:
                if (!follower.isBusy()) {
                    follower.follow(drivePreFlower2Flower2);
                    setPathState(PathState.DRIVE_PREFLOWER2_FLOWER2);
                }
                break;

            case DRIVE_PREFLOWER2_FLOWER2:
                if (!follower.isBusy()) {
                    Stopper.setPosition(stopper_block);
                    setPathState(PathState.INTAKE_FLOWER_2);
                    pathTimer.reset();
                }
                break;

            case INTAKE_FLOWER_2:
                Intake.setPower(1);
                Stopper.setPosition(stopper_block);
                if (pathTimer.seconds() > 2) {
                    Intake.setPower(0);
                    follower.follow(driveFlower2ShootPos2);
                    setPathState(PathState.DRIVE_FLOWER2_SHOOTPOS2);
                }
                break;

            case DRIVE_FLOWER2_SHOOTPOS2:
                Stopper.setPosition(stopper_open);
                if (!follower.isBusy()) {
                    pathTimer.reset();
                    setPathState(PathState.SHOOT_LOAD_3);
                }
                break;

            case SHOOT_LOAD_3:
                Intake.setPower(1);
                if (pathTimer.seconds() > 2) {
                    Intake.setPower(0);
                    Stopper.setPosition(stopper_block);
                    follower.follow(driveShootPos2Garden);
                    setPathState(PathState.DRIVE_SHOOTPOS2_GARDEN);
                }
                break;

            case DRIVE_SHOOTPOS2_GARDEN:
                Flower_A.setPosition(0.48);
                if (!follower.isBusy()) {
                    pathTimer.reset();
                    setPathState(PathState.INTAKE_GARDEN);
                }
                break;

            case INTAKE_GARDEN:
                Intake.setPower(1);
                if (pathTimer.seconds() > 1.5) {
                    Intake.setPower(0);
                    follower.follow(driveGardenPark);
                    setPathState(PathState.DRIVE_GARDEN_PARK);
                }
                break;

            case DRIVE_GARDEN_PARK:
                if (!follower.isBusy()) {
                    telemetry.addLine("Done all Paths");
                }
                break;

            default:
                telemetry.addLine("No State Commanded");
                break;
        }
    }

    public void setPathState(PathState newState) {
        pathState = newState;
        pathTimer.reset();
        shotsTriggered = false;
    }

    public void init(HardwareMap hwMap) {
        Intake = hwMap.get(DcMotor.class, "Intake");
        Intake.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void init() {
        pathState = PathState.SHOOT_PRELOAD;
        pathTimer = new ElapsedTime();
        opModeTimer = new ElapsedTime();
        opModeTimer.reset();

        follower = Constants.create(hardwareMap);

        // Initialize flywheel using FlyWheelFunction
        flywheel = new FlyWheelFunction(hardwareMap);

        // Servo and intake init
        init(hardwareMap);
        buildPaths();
        follower.setPose(startPos);
        Flower_A = hardwareMap.get(Servo.class, "Flower_A");
        Stopper = hardwareMap.get(Servo.class, "Stopper");
        Flower_A.setPosition(0.48);

        //Makes the Turret 0
        TurretFunction.lastAutoTicks = 0;
        turret.init(hardwareMap);
    }

    @Override
    public void start() {
        opModeTimer.reset();
        setPathState(pathState);
    }

    @Override
    public void loop() {
        follower.update();
        PedropathingFunction.lastAutoPose = follower.pose();


        //emergency park
        if (opModeTimer.seconds() > 28.0 && pathState != RedShooting.PathState.DRIVE_GARDEN_PARK) {
            Intake.setPower(0);
            Stopper.setPosition(stopper_block);
            Path emergencyPark = line(follower.pose(), park).linear(follower.pose(), park);
            follower.follow(emergencyPark);
            setPathState(RedShooting.PathState.DRIVE_GARDEN_PARK);
        }
        statePathUpdate();

        // Run flywheel using custom FeedForward + P controller
        flywheel.run(1685);

        turret.holdZero();

        telemetry.addData("path state", pathState.toString());
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Path time", pathTimer.seconds());
        telemetry.addData("Flywheel Velocity", flywheel.getVelocity());
        telemetry.addData("opModeTimer", String.format("%.2f", opModeTimer.seconds()));
    }

    @Override
    public void stop() {
        flywheel.stop();
    }
}
