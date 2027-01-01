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

@Autonomous(name = "RedShootingAway")
public class RedShootingAway extends OpMode {
    private Follower follower;
    private ElapsedTime pathTimer, opModeTimer;
    private FlyWheelFunction flywheel;
    private Servo Stopper;
    private DcMotor Intake;
    private Servo Flower_A;
    private TurretFunction turret = new TurretFunction();

    // --------- shooting sequence set up -------------
    public boolean shotsTriggered = false;

    public enum PathState {
        SHOOT_PRELOAD,
        DRIVE_STARTPOS_PREFLOWER1,
        DRIVE_PREFLOWER1_FLOWER1,
        INTAKE_FLOWER_1,
        DRIVE_FLOWER1_SHOOTPOS2,
        SHOOT_LOAD_2,
        DRIVE_SHOOTPOS2_FLOWER2,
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
    private double intake_flower_armPos = 0;
    private double intake_nectorBlocker_armPos = 0.405;

    // paths\positions
    PathState pathState;

    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPos        = p.of(62.041658832799214, 133.85046659881746, 270);
    private final Pose preFlower1      = p.of(46.87248321993263, 123.658672495703, 90);
    private final Pose flower1Pos      = p.of(46.87248321993263, 131.8088544529287, 90);
    private final Pose shootPos2       = p.of(55.48351494870589, 9.743591385271081, 90);
    private final Pose flower2         = p.of(9.26492198388177, 46.95549141581933, 180);
    private final Pose garden          = p.of(8.494387871056905, 7.523854663024597, 270);
    private final Pose park            = p.of(8.257362212367948, 92.13943255247183, 270);
    private final Pose shootPos1       = p.of(62.041658832799214, 133.85046659881746, 90);
    private final Pose gettingBall4Pos = p.of(37.24036697247705, 59.52293577981652, 180);

    private Path driveStartPosPreFlower1, drivePreFlower1Flower1, driveFlower1ShootPos2, driveShootPos2Flower2,
            driveFlower2ShootPos2, driveShootPos2Garden, driveGardenPark;

    private void buildPaths() {
        driveStartPosPreFlower1 = line(startPos, preFlower1)
                .linear(startPos, preFlower1);

        drivePreFlower1Flower1 = line(preFlower1, flower1Pos)
                .linear(preFlower1, flower1Pos);

        driveFlower1ShootPos2 = line(flower1Pos, shootPos2)
                .linear(flower1Pos, shootPos2);

        driveShootPos2Flower2 = line(shootPos2, flower2)
                .linear(shootPos2, flower2);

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
                if (!follower.isBusy() && pathTimer.seconds() > 15) {
                    Stopper.setPosition(stopper_open);
                    Intake.setPower(1);
                    if (pathTimer.seconds() > 18.5) {
                        Stopper.setPosition(stopper_block);
                        Intake.setPower(0);
                        Flower_A.setPosition(intake_flower_armPos);
                        follower.follow(driveStartPosPreFlower1);
                        setPathState(PathState.DRIVE_STARTPOS_PREFLOWER1);
                    }
                }
                break;

            case DRIVE_STARTPOS_PREFLOWER1:
                if (!follower.isBusy()) {
                    follower.follow(drivePreFlower1Flower1);
                    setPathState(PathState.DRIVE_PREFLOWER1_FLOWER1);
                }
                break;

            case DRIVE_PREFLOWER1_FLOWER1:
                if (!follower.isBusy()) {
                    pathTimer.reset();
                    setPathState(PathState.INTAKE_FLOWER_1);
                }
                break;

            case INTAKE_FLOWER_1:
                Intake.setPower(1);
                if (pathTimer.seconds() > 2) {
                    Intake.setPower(0);
                    follower.follow(driveFlower1ShootPos2);
                    setPathState(PathState.DRIVE_FLOWER1_SHOOTPOS2);
                }
                break;

            case DRIVE_FLOWER1_SHOOTPOS2:
                Stopper.setPosition(stopper_open);
                if (!follower.isBusy()) {
                    pathTimer.reset();
                    setPathState(PathState.SHOOT_LOAD_2);
                }
                break;

            case SHOOT_LOAD_2:
                Intake.setPower(1);
                if (pathTimer.seconds() > 2) {
                    Intake.setPower(0);
                    Stopper.setPosition(stopper_block);
                    follower.follow(driveShootPos2Flower2);
                    setPathState(PathState.DRIVE_SHOOTPOS2_FLOWER2);
                }
                break;

            case DRIVE_SHOOTPOS2_FLOWER2:
                if (!follower.isBusy()) {
                    pathTimer.reset();
                    setPathState(PathState.INTAKE_FLOWER_2);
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
        if (opModeTimer.seconds() > 28.0 && pathState != RedShootingAway.PathState.DRIVE_GARDEN_PARK) {
            Intake.setPower(0);
            Stopper.setPosition(stopper_block);
            Path emergencyPark = line(follower.pose(), park).linear(follower.pose(), park);
            follower.follow(emergencyPark);
            setPathState(RedShootingAway.PathState.DRIVE_GARDEN_PARK);
        }
        statePathUpdate();

        // Runs at defaultTargetSpeed = 1685
        flywheel.run();
        turret.holdZero();


        telemetry.addData("Path State", pathState);
        telemetry.addData("Position (X, Y)", String.format("%.2f, %.2f", follower.pose().x(), follower.pose().y()));
        telemetry.addData("Heading (deg)", String.format("%.1f", Math.toDegrees(follower.pose().heading())));
        telemetry.addData("Path Time", String.format("%.2f", pathTimer.seconds()));
        telemetry.addData("Flywheel Velocity", flywheel.getVelocity());
        telemetry.addData("opModeTimer", String.format("%.2f", opModeTimer.seconds()));
        //Hi
    }

    @Override
    public void stop() {
        flywheel.stop();
    }
}