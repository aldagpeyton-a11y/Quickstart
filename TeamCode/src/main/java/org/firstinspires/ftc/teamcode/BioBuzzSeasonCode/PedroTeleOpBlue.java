package org.firstinspires.ftc.teamcode.BioBuzzSeasonCode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Mechanisms.MecanumDrive;
import org.firstinspires.ftc.teamcode.Mechanisms.PedropathingFunction;

@TeleOp
public class PedroTeleOpBlue extends OpMode {
    private MecanumDrive drive;
    private FlyWheelFunction flywheel;
    private PedropathingFunction pedro;

    private int FlyW_On = 0;
    private DcMotor Intake;
    private Servo Stopper;
    private DcMotor Turret;
    private Servo Flower_A;
    double Intake_Amps = 0;
    String Stopper_status = "";


    public void init(){
        flywheel = new FlyWheelFunction(hardwareMap);
        drive = new MecanumDrive(hardwareMap);

        Pose fallbackStart = PoseFactory.degrees().of(132.68619836395106, 50.51894857895432, 270); // e.g., your park pose
        pedro = new PedropathingFunction(hardwareMap, fallbackStart);

        Intake = hardwareMap.get(DcMotor.class, "Intake");
        Stopper = hardwareMap.get(Servo.class, "Stopper");
        Turret = hardwareMap.get(DcMotor.class, "Turret");
        Flower_A = hardwareMap.get(Servo.class, "Flower_A");
    }

    public void start() {
        Flower_A.setPosition(0.48);
        Stopper.setPosition(0);
    }

    public void loop(){
        pedro.update();

        if (gamepad1.rightBumperWasPressed()) {
            drive.toggleSpeed();
        }

        if (gamepad1.bWasPressed()) {
            if (FlyW_On == 0) {
                FlyW_On = 1;
            } else {
                FlyW_On = 0;
            }
        }

        if (FlyW_On == 1) {
            flywheel.run();
        } else {
            flywheel.stop();
        }

        if (gamepad1.aWasPressed()) {
            if (Intake.getPower() == 0) {
                Intake.setPower(1);
            } else {
                Intake.setPower(0);
            }
        }

        if (gamepad1.xWasPressed()) {
            if (Intake.getPower() == 0) {
                Intake.setPower(-0.6);
            } else {
                Intake.setPower(0);
            }
        }

        if (Intake.getPower() != 0) {
            Intake_Amps = ((DcMotorEx) Intake).getCurrent(CurrentUnit.AMPS);
            if (Intake_Amps > 6) {
                Intake.setPower(0);
            }
        }

        if (gamepad1.yWasPressed()) {
            if (Stopper.getPosition() == 0) {
                Stopper.setPosition(0.502);
            } else {
                Stopper.setPosition(0);
            }
        }

        if (gamepad1.leftBumperWasPressed()) {
            if (Flower_A.getPosition() == 0.48) {
                Flower_A.setPosition(0.03);
            } else {
                Flower_A.setPosition(0.48);
            }
        }

        if (gamepad1.rightTriggerWasPressed()) {
            pedro.driveTo(pedro.blueShootRight);
        }

        if (gamepad1.leftTriggerWasPressed()) {
            pedro.driveTo(pedro.blueShootLeft);
        }

        boolean driverMovingSticks = Math.abs(gamepad1.left_stick_x) > 0.05 ||
                Math.abs(gamepad1.left_stick_y) > 0.05 ||
                Math.abs(gamepad1.right_stick_x) > 0.05;

        if (driverMovingSticks) {
            // Cancel Pedro Pathing and give driver immediate manual control
            pedro.cancelAutoDrive();
            drive.setDrivePowers(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);
        } else if (!pedro.isAutoDriving()) {
            // Hold still when not auto-driving and sticks are released
            drive.stop();
        }

        if (Stopper.getPosition() == 0) {
            Stopper_status = "closed";
        } else if (Stopper.getPosition() == 0.502) {
            Stopper_status = "open";
        }

        telemetry.addData("Servo Position", Stopper.getPosition());
        telemetry.addData("Intake Amps", Intake_Amps);
        telemetry.addLine(Stopper_status);
        telemetry.addData("Drive Speed", drive.getSpeedMode());
        telemetry.addData("Flywheel Velocity", flywheel.getVelocity());
        telemetry.addData("Flywheel On", FlyW_On == 1);
        telemetry.addData("Auto Driving", pedro.isAutoDriving());
        telemetry.addData("Pose (X, Y)", String.format("%.1f, %.1f", pedro.getPose().x(), pedro.getPose().y()));
        telemetry.update();
    }

    @Override
    public void stop() {
        flywheel.stop();
        pedro.cancelAutoDrive();
    }
}


