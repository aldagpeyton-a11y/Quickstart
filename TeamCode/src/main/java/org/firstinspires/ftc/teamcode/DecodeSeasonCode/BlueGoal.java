package org.firstinspires.ftc.teamcode.DecodeSeasonCode;
/*
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous
@Disabled
public class BlueGoal extends OpMode {
    private Follower follower;
    private Timer pathTimer, opModeTimer;
   private DcMotor Fly_W;
    private Servo Revolver;
   private DcMotor Intake;
   double  ticksPerRev;
  // private ColorSensor CS_REV_ColorRangeSensor;

    //public int p1_color;
  // public int p2_color;
   //public int p3_color;
double FlyWSpeed;
//double CS_Distance;

// --------- shooting sequence set up -------------
    private final ShootingSequence shoot = new ShootingSequence();

    //private final ShootingSequence21 shoot21 = new ShootingSequence21();

    public boolean shotsTriggered = false;

    public enum PathState {
        //START POSITION-END POSITION
        //drive state - movement
        //shoot state - shoot

        DRIVE_STARTPOS_SHOOT_POS,
        SHOOT_PRELOAD,
        DRIVE_SHOOTPOS_TURNINGPOS,
        DRIVE_TURNINGPOS_LININGUPPOS,
        DRIVE_LININGUPPOS_GETTINGBALL1POS,
        DRIVE_GETTINGBALL1POS_GETTINGBALL2POS,
        DRIVE_GETTINGBALL2POS_GETTINGBALL3POS,
        DRIVE_GETTINGBALL3POS_SHOOTPOS,
        SHOOT_BALLS_1,
        DRIVE_SHOOTPOS_TURNINGPOS2,
        DRIVE_TURNINGPOS2_GETTINGBALL4POS,
        DRIVE_GETTINGBALL4POS_GETTINGBALL5POS,
        DRIVE_GETTINGBALL5POS_GETTINGBALL6POS,
        DRIVE_GETTINGBALL6POS_SHOOTPOS,
        SHOOT_BALLS_2,
        DRIVE_SHOOTPOS_OUTSIDEPOS,

    }
    // revolver constants
    private final double Revolver_intake_p1 = 0.134;
    private final double revolver_intake_p2 = 0.07;
    private final double revolver_intake_p3 = 0.;

// paths\positions
    PathState pathState;

    private final Pose startPos = new Pose (20.06605504587156, 122.14311926605502, Math.toRadians(323));

    private final Pose shootPos = new Pose(58.113761467889915, 90.70091743119265, Math.toRadians(320));

    private final Pose turningPos = new Pose(58.113761467889915, 90.70091743119265, Math.toRadians(180));

    private final Pose liningUp1 = new Pose (30.24036697247705, 73.09541284403669, Math.toRadians(180));

    private final Pose cameraPos = new Pose(58.113761467889915, 90.70091743119265, Math.toRadians(265));

    private final Pose gettingBall1Pos = new Pose(26.22018348623851, 73.09541284403669, Math.toRadians(180));

    private final Pose gettingBall2Pos = new Pose(22.96422018348622, 73.09541284403669, Math.toRadians(180));

    private final Pose gettingBall3Pos = new Pose(15.46422018348622, 73.09541284403669, Math.toRadians(180));

    private final Pose gettingBall4Pos = new Pose(37.24036697247705, 59.52293577981652, Math.toRadians(180));


    private PathChain driveStartPosShootPos, driveShootPosTurningPos, driveTurningLiningUp1, diveLineUpOneGettingBall1Pos, driveGettingBall1PosGettingBall2Pos,
            driveGettingBall2PosGettingBall3Pos, driveGettingBall3PosShootPos, driveShootPosTurningPos2;

    private void buildPaths(){
        // put in coordinates for starting pose then ending pose
        driveStartPosShootPos = follower.pathBuilder()
                .addPath(new BezierLine(startPos, shootPos))
                .setLinearHeadingInterpolation(startPos.getHeading(), shootPos.getHeading())
                .build();

        driveShootPosTurningPos = follower.pathBuilder()
                .addPath(new BezierLine(shootPos, turningPos))
                .setLinearHeadingInterpolation(shootPos.getHeading(), turningPos.getHeading())
                .build();

        driveTurningLiningUp1 = follower.pathBuilder()
                .addPath(new BezierLine(turningPos, liningUp1))
                .setLinearHeadingInterpolation(turningPos.getHeading(), liningUp1.getHeading())
                .build();

        diveLineUpOneGettingBall1Pos = follower.pathBuilder()
                .addPath(new BezierLine(liningUp1, gettingBall1Pos))
                .setLinearHeadingInterpolation(liningUp1.getHeading(), gettingBall1Pos.getHeading())
                .build();

        driveGettingBall1PosGettingBall2Pos = follower.pathBuilder()
                .addPath(new BezierLine(gettingBall1Pos, gettingBall2Pos))
                .setLinearHeadingInterpolation(gettingBall1Pos.getHeading(), gettingBall2Pos.getHeading())
                .build();

        driveGettingBall2PosGettingBall3Pos = follower.pathBuilder()
                .addPath(new BezierLine(gettingBall2Pos, gettingBall3Pos))
                .setLinearHeadingInterpolation(gettingBall2Pos.getHeading(), gettingBall3Pos.getHeading())
                .build();

        driveGettingBall3PosShootPos = follower.pathBuilder()
                .addPath(new BezierLine(gettingBall3Pos, shootPos))
                .setLinearHeadingInterpolation(gettingBall3Pos.getHeading(), shootPos.getHeading())
                .build();

        driveShootPosTurningPos2 = follower.pathBuilder()
                .addPath(new BezierLine(shootPos, turningPos))
                .setLinearHeadingInterpolation(shootPos.getHeading(), turningPos.getHeading())
                .build();
    }

    public void statePathUpdate() {
        switch(pathState) {
            case DRIVE_STARTPOS_SHOOT_POS:
                follower.followPath(driveStartPosShootPos, true);
                setPathState(PathState.SHOOT_PRELOAD); //reset teh timer & make new state
                pathTimer.resetTimer();
                break;

            case SHOOT_PRELOAD:
                //check is follower done it's path?
                if (!follower.isBusy() & pathTimer.getElapsedTimeSeconds() > 1.5) {

                    if (!shotsTriggered) {
                        shoot.fire(1);
                        shotsTriggered = true;
                    }
                    else if(shotsTriggered && !shoot.isBusy()){
                        follower.followPath(driveShootPosTurningPos, true);
                        setPathState(PathState.DRIVE_SHOOTPOS_TURNINGPOS);
                    }
                }

                break;
            case DRIVE_SHOOTPOS_TURNINGPOS:
                follower.followPath(driveTurningLiningUp1, true);
                setPathState(PathState.DRIVE_TURNINGPOS_LININGUPPOS);
                pathTimer.resetTimer();

                break;
            case DRIVE_TURNINGPOS_LININGUPPOS:
                Intake.setPower(0.9);
                follower.followPath(driveTurningLiningUp1, true);
                setPathState(PathState.DRIVE_LININGUPPOS_GETTINGBALL1POS);
                pathTimer.resetTimer();

                break;
            case DRIVE_LININGUPPOS_GETTINGBALL1POS:
                Revolver.setPosition(Revolver_intake_p1);
                Intake.setPower(0.9);
               // CS_Distance = ((DistanceSensor) CS_REV_ColorRangeSensor).getDistance(DistanceUnit.CM);
               // if (CS_REV_ColorRangeSensor.blue() > CS_REV_ColorRangeSensor.green() && CS_Distance <= 5.7) {
                 //   p1_color = 2;
               // } else if (CS_REV_ColorRangeSensor.green() > CS_REV_ColorRangeSensor.blue() && CS_Distance <= 5.7) {
                  //  p1_color = 1;
              //  }

                if (pathTimer.getElapsedTimeSeconds() > 2) {
                    follower.followPath(diveLineUpOneGettingBall1Pos, true);
                    setPathState(PathState.DRIVE_GETTINGBALL1POS_GETTINGBALL2POS);
                    pathTimer.resetTimer();
                }
                break;
            case DRIVE_GETTINGBALL1POS_GETTINGBALL2POS:
                Revolver.setPosition(Revolver_intake_p1);
                //CS_Distance = ((DistanceSensor) CS_REV_ColorRangeSensor).getDistance(DistanceUnit.CM);
                //if (CS_REV_ColorRangeSensor.blue() > CS_REV_ColorRangeSensor.green() && CS_Distance <= 5.7) {
                 //   p1_color = 2;
             //   } else if (CS_REV_ColorRangeSensor.green() > CS_REV_ColorRangeSensor.blue() && CS_Distance <= 5.7) {
             //       p1_color = 1;
             //   }
                if(pathTimer.getElapsedTimeSeconds() > 2 ) {
                    Revolver.setPosition(revolver_intake_p2);
                    follower.followPath(driveGettingBall1PosGettingBall2Pos, true);
                    setPathState(PathState.DRIVE_GETTINGBALL2POS_GETTINGBALL3POS);
                    pathTimer.resetTimer();
                }
                break;

            case DRIVE_GETTINGBALL2POS_GETTINGBALL3POS:
                Revolver.setPosition(revolver_intake_p2);
                //CS_Distance = ((DistanceSensor) CS_REV_ColorRangeSensor).getDistance(DistanceUnit.CM);
             //   if (CS_REV_ColorRangeSensor.blue() > CS_REV_ColorRangeSensor.green() && CS_Distance <= 5.7) {
               //     p3_color = 2;
              //  } else if (CS_REV_ColorRangeSensor.green() > CS_REV_ColorRangeSensor.blue() && CS_Distance <= 5.7) {
              //      p3_color = 1;
               // }

                if (pathTimer.getElapsedTimeSeconds() > 2) {
                    Revolver.setPosition(revolver_intake_p3);
                    follower.followPath(driveGettingBall2PosGettingBall3Pos, true);
                    setPathState(PathState.DRIVE_GETTINGBALL3POS_SHOOTPOS);
                    pathTimer.resetTimer();
                }

                break;
            case DRIVE_GETTINGBALL3POS_SHOOTPOS:
               // CS_Distance = ((DistanceSensor) CS_REV_ColorRangeSensor).getDistance(DistanceUnit.CM);
               // if (CS_REV_ColorRangeSensor.blue() > CS_REV_ColorRangeSensor.green() && CS_Distance <= 5.7) {
               //     p2_color = 2;
              //  } else if (CS_REV_ColorRangeSensor.green() > CS_REV_ColorRangeSensor.blue() && CS_Distance <= 5.7) {
                 //   p2_color = 1;
               // }

                if(pathTimer.getElapsedTimeSeconds() > 2 ) {
                    follower.followPath(driveGettingBall3PosShootPos);
                    setPathState(PathState.SHOOT_BALLS_1);
                    Intake.setPower(0);
                    pathTimer.resetTimer();
                }
                break;
            case SHOOT_BALLS_1:
                if (!follower.isBusy() & pathTimer.getElapsedTimeSeconds() > 2) {

                    if (!shotsTriggered) {
                        shoot.fire(1);
                        shotsTriggered = true;
                    }
                    else if(shotsTriggered && !shoot.isBusy()){
                        follower.followPath(driveShootPosTurningPos, true);
                        setPathState(PathState.DRIVE_SHOOTPOS_TURNINGPOS2);
                    }
                }

                break;

            case DRIVE_SHOOTPOS_TURNINGPOS2:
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
        pathTimer.resetTimer();

        shotsTriggered = false;
    }
    public void init(HardwareMap hwMap) {
        Revolver = hwMap.get(Servo.class, "Revolver");
        //CS_REV_ColorRangeSensor = hwMap.get(ColorSensor.class, "CS");
        Intake = hwMap.get(DcMotor.class, "Intake");
        Intake.setDirection(DcMotorSimple.Direction.REVERSE);

    }

    @Override
    public void init() {
pathState = PathState.DRIVE_STARTPOS_SHOOT_POS;
pathTimer = new Timer();
opModeTimer = new Timer();
opModeTimer.resetTimer();
follower = Constants.createFollower(hardwareMap);
        //DC motor code
        Fly_W = hardwareMap.get(DcMotor.class,"Fly W");//point to put the name of the name of the motor in configuration here in green motor
        Fly_W.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        ticksPerRev = Fly_W.getMotorType().getTicksPerRev();
        Fly_W.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Fly_W.setDirection(DcMotorSimple.Direction.FORWARD);
// TODO add in any other init mechanisms
shoot.init(hardwareMap);
init(hardwareMap);
        buildPaths();
        follower.setPose(startPos);
    }

    public void start() {
        opModeTimer.resetTimer();
        setPathState(pathState);
    }

    @Override
    public void loop() {
follower.update(); //always have to do this in order to update the pedropathing
        shoot.update();
        statePathUpdate();


        telemetry.addData("path state", pathState. toString());
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("Path time", pathTimer.getElapsedTimeSeconds());
        FlyWSpeed = 1500;
        ((DcMotorEx) Fly_W).setVelocity(FlyWSpeed);



    }
}
*/