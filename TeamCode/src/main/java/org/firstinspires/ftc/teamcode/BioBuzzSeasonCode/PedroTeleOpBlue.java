package org.firstinspires.ftc.teamcode.BioBuzzSeasonCode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Mechanisms.MecanumDrive;
import org.firstinspires.ftc.teamcode.Mechanisms.PedropathingFunction;

@TeleOp(name = "PedroTeleOpBlue")
public class PedroTeleOpBlue extends OpMode {
    private MecanumDrive drive;
    private FlyWheelFunction flywheel;
    private PedropathingFunction pedro;
    private TurretFunction turret = new TurretFunction();

    private int FlyW_On = 0;
    private DcMotor Intake;
    private Servo Stopper;
    private Servo Flower_A;
    double Intake_Amps = 0;
    String Stopper_status = "";

    // Timer and flags for the 3-second auto-feed after arriving at shoot position
    private ElapsedTime autoFeedTimer = new ElapsedTime();
    private boolean readyToAutoFeed = false;
    private boolean autoFeeding = false;

    @Override
    public void init() {
        flywheel = new FlyWheelFunction(hardwareMap);
        drive = new MecanumDrive(hardwareMap);

        Pose fallbackStart = PoseFactory.degrees().of(132.68619836395106, 50.51894857895432, 270);
        pedro = new PedropathingFunction(hardwareMap, fallbackStart);

        turret.init(hardwareMap);


        Intake = hardwareMap.get(DcMotor.class, "Intake");
        Intake.setDirection(DcMotorSimple.Direction.REVERSE); // Matches your BlueShooting / BlockCode direction
        Stopper = hardwareMap.get(Servo.class, "Stopper");
        Flower_A = hardwareMap.get(Servo.class, "Flower_A");
    }

    @Override
    public void start() {
        Flower_A.setPosition(0.48);
        Stopper.setPosition(0);
    }

    @Override
    public void loop() {
        pedro.update();
        turret.holdZero();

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
            autoFeeding = false; // Cancel auto-timer if driver toggles intake manually
            if (Intake.getPower() == 0) {
                Intake.setPower(1);
            } else {
                Intake.setPower(0);
            }
        }

        if (gamepad1.xWasPressed()) {
            autoFeeding = false;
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
                autoFeeding = false;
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
            Intake.setPower(0);
            readyToAutoFeed = false;
            autoFeeding = false;
            pedro.driveTo(pedro.blueShootRight);
            Stopper.setPosition(0.502);
            FlyW_On = 1;
        }

        if (gamepad1.leftTriggerWasPressed()) {
            Intake.setPower(0);
            readyToAutoFeed = false;
            autoFeeding = false;
            pedro.driveTo(pedro.blueShootLeft);
            Stopper.setPosition(0.502);
            FlyW_On = 1;
        }

        // 1. Latch arrival when Pedro finishes driving to either blue shoot spot
        if (pedro.justArrived()) {
            if (pedro.getCurrentTarget() == pedro.blueShootRight ||
                    pedro.getCurrentTarget() == pedro.blueShootLeft) {
                readyToAutoFeed = true;
            }
        }

        // 2. Once arrived AND flywheel is up to speed, turn on Intake and RESET autoFeedTimer
        if (readyToAutoFeed && flywheel.getVelocity() >= 1685) {
            Intake.setPower(1);
            autoFeedTimer.reset(); // <-- Reset timer right when intake turns on!
            autoFeeding = true;
            readyToAutoFeed = false;
        }

        // 3. Shut off Intake automatically after 3.0 seconds
        if (autoFeeding && autoFeedTimer.seconds() >= 3.0) {
            Intake.setPower(0);
            Stopper.setPosition(0); // Optional: closes stopper after shooting finishes
            autoFeeding = false;
        }

        boolean driverMovingSticks = Math.abs(gamepad1.left_stick_x) > 0.05 ||
                Math.abs(gamepad1.left_stick_y) > 0.05 ||
                Math.abs(gamepad1.right_stick_x) > 0.05;

        if (driverMovingSticks) {
            // Cancel Pedro Pathing and give driver immediate manual control
            pedro.cancelAutoDrive();
            readyToAutoFeed = false;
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
        telemetry.addData("Auto Feed Timer", autoFeeding ? String.format("%.2f / 3.0s", autoFeedTimer.seconds()) : "Off");
        telemetry.addData("Pose (X, Y)", String.format("%.1f, %.1f", pedro.getPose().x(), pedro.getPose().y()));
        telemetry.addData("Turret Ticks", turret.getTurretTicks());
        telemetry.update();
    }

    @Override
    public void stop() {
        flywheel.stop();
        pedro.cancelAutoDrive();
    }
}


