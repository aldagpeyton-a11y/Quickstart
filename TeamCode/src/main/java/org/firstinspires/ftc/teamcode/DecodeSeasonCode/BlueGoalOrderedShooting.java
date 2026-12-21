package org.firstinspires.ftc.teamcode.DecodeSeasonCode;
/*
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.Mechanisms.ColorSensorTestBench;
import org.firstinspires.ftc.teamcode.Mechanisms.MecanumDrive;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.net.HttpURLConnection;
import java.net.URL;

@Autonomous
@Disabled
public class BlueGoalOrderedShooting extends OpMode {
    private Follower follower;
    private Timer pathTimer, opModeTimer;
   private DcMotor Fly_W;
    private Servo Revolver;
    private Limelight3A limelight;
    private IMU imu;
   private DcMotor Intake;
   private MecanumDrive drive;
   double  ticksPerRev;

   public int p1_color;
   public int p2_color;
   public int p3_color;

   private int detectedTag = -1;

   private int aprilTag;



double FlyWSpeed;
//double aimOffsetDegrees = -5; //aim 5 degrees left

// --------- shooting sequence set up -------------
    private final ShootingSequence shoot = new ShootingSequence();

    private final ShootingSequence21 shoot21 = new ShootingSequence21();
    private final ShootingSequence22 shoot22 = new ShootingSequence22();
    private final ShootingSequence23 shoot23 = new ShootingSequence23();

    ColorSensorTestBench bench = new ColorSensorTestBench();
    ColorSensorTestBench.DetectedColor detectedColor;

    public boolean shotsTriggered = false;
    private boolean pathStarted = false;

    public enum PathState {
        //START POSITION-END POSITION
        //drive state - movement
        //shoot state - shoot

        DRIVE_STARTPOS_SHOOT_POS,
        DRIVE_SHOOT_POS_CAMERA_POS,
        DRIVE_CAMERA_POS_SHOOT_POS,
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
    private final double revolver_intake_p3 = 0;
    private final double revolver_launch1 = 0.015;

// paths\positions
    PathState pathState;

    private final Pose startPos = new Pose (20.06605504587156, 122.14311926605502, Math.toRadians(323));

    private final Pose shootPos = new Pose(58.113761467889915, 90.70091743119265, Math.toRadians(320));

    private final Pose turningPos = new Pose(58.113761467889915, 90.70091743119265, Math.toRadians(180));

    private final Pose liningUp1 = new Pose (30.24036697247705, 73.09541284403669, Math.toRadians(180));

    private final Pose cameraPos = new Pose(58.113761467889915, 100.70091743119265, Math.toRadians(0));

    private final Pose gettingBall1Pos = new Pose(26.22018348623851, 73.09541284403669, Math.toRadians(180));

    private final Pose gettingBall2Pos = new Pose(22.96422018348622, 73.09541284403669, Math.toRadians(180));

    private final Pose gettingBall3Pos = new Pose(15.46422018348622, 73.09541284403669, Math.toRadians(180));

    private final Pose gettingBall4Pos = new Pose(37.24036697247705, 59.52293577981652, Math.toRadians(180));


    private PathChain driveStartPosShootPos, driveShootPosCameraPos, driveCameraPosShootPos, driveShootPosTurningPos, driveTurningLiningUp1, diveLineUpOneGettingBall1Pos, driveGettingBall1PosGettingBall2Pos,
            driveGettingBall2PosGettingBall3Pos, driveGettingBall3PosShootPos, driveShootPosTurningPos2;

    private void buildPaths(){
        // put in coordinates for starting pose then ending pose
        driveStartPosShootPos = follower.pathBuilder()
                .addPath(new BezierLine(startPos, shootPos))
                .setLinearHeadingInterpolation(startPos.getHeading(), shootPos.getHeading())
                .build();

        driveShootPosCameraPos = follower.pathBuilder()
                .addPath(new BezierLine(shootPos, cameraPos))
                .setLinearHeadingInterpolation(shootPos.getHeading(), cameraPos.getHeading())
                .build();

        driveCameraPosShootPos = follower.pathBuilder()
                .addPath(new BezierLine(cameraPos, shootPos))
                .setLinearHeadingInterpolation(cameraPos.getHeading(), shootPos.getHeading())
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
                if (!pathStarted) {
                    Revolver.setPosition(revolver_launch1);
                    follower.followPath(driveStartPosShootPos, true);
                    pathStarted = true;
                }
                    if (!follower.isBusy()) {
                        pathStarted = false;
                        setPathState(PathState.DRIVE_SHOOT_POS_CAMERA_POS); //reset teh timer & make new state
                        pathTimer.resetTimer();
                    }
                break;

            case DRIVE_SHOOT_POS_CAMERA_POS:
                if (!pathStarted) {
                    follower.followPath(driveShootPosCameraPos, false);
                    pathStarted = true;
                }
                if (!follower.isBusy()) {
                    setPathState(PathState.DRIVE_CAMERA_POS_SHOOT_POS);
                    pathStarted = false;
                    pathTimer.resetTimer();
                }
                break;

            case DRIVE_CAMERA_POS_SHOOT_POS:

                // Make sure we are using the AprilTag pipeline
                limelight.pipelineSwitch(2);
                LLResult ll = limelight.getLatestResult();
                if (ll != null && ll.isValid() && ll.getFiducialResults().size() > 0) {
                    int tagId = ll.getFiducialResults().get(0).getFiducialId();
                    telemetry.addData("Detected Tag", tagId);

                    // Check for tags 21, 22, 23
                    if (tagId == 21 || tagId == 22 || tagId == 23) {
                        aprilTag = tagId; // store which tag we saw
                        if (!pathStarted) {
                            follower.followPath(driveCameraPosShootPos, false);
                            pathStarted = true;
                        }
                        if (!follower.isBusy()) {
                            setPathState(PathState.SHOOT_PRELOAD);
                            pathStarted = false;
                            pathTimer.resetTimer();
                        }
                    }
                }
                break;

            case SHOOT_PRELOAD:
                //check is follower done it's path?
                limelight.pipelineSwitch(0);
                if (!autoAim()) {
                    break;
                }

                if (!shotsTriggered) {
                    if (aprilTag == 21) shoot21.fire(1);
                    if (aprilTag == 22) shoot22.fire(1);
                    if (aprilTag == 23) shoot23.fire(1);
                    shotsTriggered = true;
                }
                if (!follower.isBusy() & pathTimer.getElapsedTimeSeconds() > 1.5) {

                    if (!shotsTriggered && aprilTag == 21) {
                        shoot21.fire(1);
                        shotsTriggered = true;
                    }
                    if (!shotsTriggered && aprilTag == 22) {
                        shoot22.fire(1);
                        shotsTriggered = true;
                    }
                    if (!shotsTriggered && aprilTag == 23) {
                        shoot23.fire(1);
                        shotsTriggered = true;
                    } else if (shotsTriggered && !shoot21.isBusy() && !shoot22.isBusy() && !shoot23.isBusy()) {
                        follower.followPath(driveShootPosTurningPos, true);
                        setPathState(PathState.DRIVE_SHOOTPOS_TURNINGPOS);
                    }

                }

                break;
            case DRIVE_SHOOTPOS_TURNINGPOS:
                if (!pathStarted) {
                    follower.followPath(driveTurningLiningUp1, false);
                    pathStarted = true;
                }
                if (!follower.isBusy()) {
                    setPathState(PathState.DRIVE_TURNINGPOS_LININGUPPOS);
                    pathStarted = false;
                    pathTimer.resetTimer();
                }

                break;
            case DRIVE_TURNINGPOS_LININGUPPOS:
                Intake.setPower(0.9);
                if (!pathStarted) {
                    follower.followPath(driveTurningLiningUp1, false);
                    pathStarted = true;
                }
                if (!follower.isBusy()) {
                    pathStarted = false;
                    setPathState(PathState.DRIVE_LININGUPPOS_GETTINGBALL1POS);
                    pathTimer.resetTimer();
                }

                break;
            case DRIVE_LININGUPPOS_GETTINGBALL1POS:
                Revolver.setPosition(Revolver_intake_p1);
                Intake.setPower(0.9);

                if (pathTimer.getElapsedTimeSeconds() > 2) {
                    if (!pathStarted) {
                        follower.followPath(diveLineUpOneGettingBall1Pos, false);
                        pathStarted = true;
                    }
                    if (!follower.isBusy()) {
                        setPathState(PathState.DRIVE_GETTINGBALL1POS_GETTINGBALL2POS);
                        pathStarted = false;
                        pathTimer.resetTimer();
                    }
                }
                break;
            case DRIVE_GETTINGBALL1POS_GETTINGBALL2POS:
                if (detectedColor == ColorSensorTestBench.DetectedColor.PURPLE){
                    p1_color = 2;
                } else if (detectedColor == ColorSensorTestBench.DetectedColor.GREEN) {
                    p1_color = 1;
                }
                shoot21.setP1Color(p1_color);
                shoot22.setP1Color(p1_color);
                shoot23.setP1Color(p1_color);
                if(pathTimer.getElapsedTimeSeconds() > 2 && p1_color != 0) {
                    Revolver.setPosition(revolver_intake_p2);
                    if (!pathStarted) {
                        follower.followPath(driveGettingBall1PosGettingBall2Pos, false);
                        pathStarted = true;
                    }
                    if (!follower.isBusy()) {
                        setPathState(PathState.DRIVE_GETTINGBALL2POS_GETTINGBALL3POS);
                        pathStarted = false;
                        pathTimer.resetTimer();
                    }
                }
                break;

            case DRIVE_GETTINGBALL2POS_GETTINGBALL3POS:
                Revolver.setPosition(revolver_intake_p2);
                if (detectedColor == ColorSensorTestBench.DetectedColor.PURPLE){
                    p3_color = 2;
                } else if (detectedColor == ColorSensorTestBench.DetectedColor.GREEN) {
                    p3_color = 1;
                }
                shoot21.setP3Color(p3_color);
                shoot22.setP3Color(p3_color);
                shoot23.setP3Color(p3_color);

                if (pathTimer.getElapsedTimeSeconds() > 2 && p3_color != 0) {
                    Revolver.setPosition(revolver_intake_p3);
                    if (!pathStarted) {
                        follower.followPath(driveGettingBall2PosGettingBall3Pos, false);
                        pathStarted = true;
                    }
                    if (!follower.isBusy()) {
                        setPathState(PathState.DRIVE_GETTINGBALL3POS_SHOOTPOS);
                        pathStarted = false;
                        pathTimer.resetTimer();
                    }
                }

                break;
            case DRIVE_GETTINGBALL3POS_SHOOTPOS:
                if (detectedColor == ColorSensorTestBench.DetectedColor.PURPLE){
                    p2_color = 2;
                } else if (detectedColor == ColorSensorTestBench.DetectedColor.GREEN) {
                    p2_color = 1;
                }
                shoot21.setP2Color(p2_color);
                shoot22.setP2Color(p2_color);
                shoot23.setP2Color(p2_color);

                if(pathTimer.getElapsedTimeSeconds() > 2 && p2_color != 0) {
                    if (!pathStarted) {
                        follower.followPath(driveGettingBall3PosShootPos, false);
                        pathStarted = true;
                    }
                    if (!follower.isBusy()) {
                        setPathState(PathState.SHOOT_BALLS_1);
                        pathStarted = false;
                        Intake.setPower(0);
                        pathTimer.resetTimer();
                    }
                }
                break;
            case SHOOT_BALLS_1:
                limelight.pipelineSwitch(0);

                if(!autoAim()) {
                    break;
                }

                if (!shotsTriggered) {
                    if (aprilTag == 21) shoot21.fire(1);
                    if (aprilTag == 22) shoot22.fire(1);
                    if (aprilTag == 23) shoot23.fire(1);
                    shotsTriggered = true;
                }
                if (!follower.isBusy() & pathTimer.getElapsedTimeSeconds() > 2) {

                    if (!shotsTriggered && aprilTag == 21) {
                        shoot21.fire(1);
                        shotsTriggered = true;
                    }
                    if (!shotsTriggered && aprilTag == 22) {
                        shoot22.fire(1);
                        shotsTriggered = true;
                    }
                    if (!shotsTriggered && aprilTag == 23) {
                        shoot23.fire(1);
                        shotsTriggered = true;
                    } else if (shotsTriggered && !shoot21.isBusy() && !shoot22.isBusy() && !shoot23.isBusy()) {
                        follower.followPath(driveShootPosTurningPos, true);
                        if (!follower.isBusy()) {
                            setPathState(PathState.DRIVE_SHOOTPOS_TURNINGPOS);
                        }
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

    private boolean autoAim() {
        LLResult ll = limelight.getLatestResult();

        if (ll == null || !ll.isValid()) {
            telemetry.addLine("No LL Target");
            return false;
        }

        if (ll.getFiducialResults().size() == 0) {
            telemetry.addLine("No Fiducial Results");
            return false;
        }

        int tagId = ll.getFiducialResults().get(0).getFiducialId();

        if (tagId != 20) {
            telemetry.addData("Wrong Tag", tagId);
            return false;
        }

        double tx = ll.getTx(); // if offseting angle add - aimOffsetDegrees
        double kP = 0.015; //tuning constant
        double minPower = 0.08; // prevents deadzone

        double turn = kP * tx;

        if (Math.abs(turn) < minPower) {
            turn = Math.signum(turn) * minPower;
        }

        if (Math.abs(tx) < 1.0) {
            drive.setDrivePowers(0, 0, 0);
            telemetry.addLine("Aimed");
            return true;
        }

        drive.setDrivePowers(0, 0, turn);
        telemetry.addData("Aiming tx", tx);
        return false;
    }

    private boolean inAutoAimState() {
        return pathState == PathState.SHOOT_PRELOAD ||
                pathState == PathState.SHOOT_BALLS_1;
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

    private JSONObject getLimelightJSON() {
        try {
            URL url = new URL("http://10.0.0.11:5807/json");
            HttpURLConnection conn = (HttpURLConnection) url.openConnection();
            conn.setRequestMethod("GET");

            BufferedReader reader = new BufferedReader(new InputStreamReader(conn.getInputStream()));
            StringBuilder sb = new StringBuilder();
            String line;

            while ((line = reader.readLine()) != null) {
                sb.append(line);
            }

            reader.close();
            return new JSONObject(sb.toString());
        } catch (Exception e) {
            telemetry.addData("LL Error", e.getMessage());
        }
        return null;
    }

    @Override
    public void init() {
pathState = PathState.DRIVE_STARTPOS_SHOOT_POS;
pathTimer = new Timer();
opModeTimer = new Timer();
opModeTimer.resetTimer();
follower = Constants.createFollower(hardwareMap);
drive = new MecanumDrive(hardwareMap);
p1_color = 2;
p2_color = 1;
p3_color = 2;
        shoot21.setP1Color(p1_color);
        shoot21.setP2Color(p2_color);
        shoot21.setP3Color(p3_color);
        shoot22.setP1Color(p1_color);
        shoot22.setP2Color(p2_color);
        shoot22.setP3Color(p3_color);
        shoot23.setP1Color(p1_color);
        shoot23.setP2Color(p2_color);
        shoot23.setP3Color(p3_color);
        //DC motor code
        Fly_W = hardwareMap.get(DcMotor.class,"Fly W");//point to put the name of the name of the motor in configuration here in green motor
        Fly_W.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        ticksPerRev = Fly_W.getMotorType().getTicksPerRev();
        Fly_W.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Fly_W.setDirection(DcMotorSimple.Direction.FORWARD);
        //camera code
        limelight = hardwareMap.get(Limelight3A.class, "cam");
        limelight.pipelineSwitch(2);
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot revHubOrientationOnRobot = new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.UP);
        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));

        JSONObject data = getLimelightJSON();
        if (data != null && data.has("Results")) {
            try {
                JSONArray tags = data.getJSONArray("targets_Fiducials");

                if (tags.length() > 0) {
                    JSONObject tag = tags.getJSONObject(0);
                    int tagID = tag.getInt("fiducialID");
                    detectedTag = tagID;
                }

                if (tags.length() > 0) {

                    JSONObject tag = tags.getJSONObject(0);
                    int tagID = tag.getInt("fiducialID");

                    telemetry.addData("Detected Tag", tagID);

                    detectedTag = tagID;
                }
            } catch (Exception e) {
                telemetry.addData("JSON Parse Error", e.getMessage());
            }
        }
// TODO add in any other init mechanisms
shoot21.init(hardwareMap);
        shoot22.init(hardwareMap);
        shoot23.init(hardwareMap);
init(hardwareMap);
bench.init(hardwareMap);
        buildPaths();
        follower.setPose(startPos);
    }

    public void start() {
        opModeTimer.resetTimer();
        setPathState(pathState);
        limelight.start();
    }

    @Override
    public void loop() {
follower.update(); //always have to do this in order to update the pedropathing

        shoot21.update();
        shoot22.update();
        shoot23.update();
        p1_color = shoot21.getP1Color();
        p2_color = shoot21.getP2Color();
        p3_color = shoot21.getP3color();
        p1_color = shoot22.getP1Color();
        p2_color = shoot22.getP2Color();
        p3_color = shoot22.getP3color();
        p1_color = shoot23.getP1Color();
        p2_color = shoot23.getP2Color();
        p3_color = shoot23.getP3color();

        /*if (!inAutoAimState()) {
            drive.setDrivePowers(
                    follower.driveSignal
            );
        } */
/*
        statePathUpdate();

        telemetry.addData("Color Detected", detectedColor);
        detectedColor = bench.getDetectedColor(telemetry);
        telemetry.addData("path state", pathState. toString());
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("Path time", pathTimer.getElapsedTimeSeconds());
        telemetry.addData("P1 Color", p1_color);
        telemetry.addData("P2 Color", p2_color);
        telemetry.addData("P3 color", p3_color);
        FlyWSpeed = 1500;
        ((DcMotorEx) Fly_W).setVelocity(FlyWSpeed);

        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        limelight.updateRobotOrientation(orientation.getYaw());
        LLResult llResult = limelight.getLatestResult();

        if (llResult != null && llResult.isValid()) {
            Pose3D botPose = llResult.getBotpose_MT2();
            telemetry.addData("Target X", llResult.getTx());
            telemetry.addData("Target Y", llResult.getTy());
            telemetry.addData("Target Area", llResult.getTa());
            telemetry.addData("Bot Pose", botPose.toString());
            telemetry.addData("Yaw", botPose.getOrientation().getYaw());
            telemetry.addData("April Tag", aprilTag);
        }


    }
}

*/