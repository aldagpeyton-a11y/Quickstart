package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class MecanumDrive {
    private DcMotor FL, FR, BL, BR;

    private final double driveSpeedSlow = 0.4;
    private final double driveSpeedFast = 1.0;
    private double driveSpeedMultiplier = driveSpeedFast;

    public MecanumDrive(HardwareMap hardwareMap) {
        FL = hardwareMap.get(DcMotor.class, "FL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BL = hardwareMap.get(DcMotor.class, "BL");
        BR = hardwareMap.get(DcMotor.class, "BR");

        // Reverse motors so the robot drives correctly
        FL.setDirection(DcMotorSimple.Direction.REVERSE);
        BL.setDirection(DcMotorSimple.Direction.REVERSE);
        FR.setDirection(DcMotorSimple.Direction.FORWARD);
        BR.setDirection(DcMotorSimple.Direction.FORWARD);

        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // Toggle between fast (1.0) and slow (0.4) drive speed
    public void toggleSpeed() {
        if (driveSpeedMultiplier == driveSpeedFast) {
            driveSpeedMultiplier = driveSpeedSlow;
        } else {
            driveSpeedMultiplier = driveSpeedFast;
        }
    }

    public double getDriveSpeedMultiplier() {
        return driveSpeedMultiplier;
    }

    public String getSpeedMode() {
        return (driveSpeedMultiplier == driveSpeedFast) ? "FAST" : "SLOW";
    }

    // x = strafe, y = forward/back, turn = rotation
    public void setDrivePowers(double x, double y, double turn) {
        x *= driveSpeedMultiplier;
        y *= driveSpeedMultiplier;
        turn *= driveSpeedMultiplier;

        double fl = y + x + turn;
        double fr = y - x - turn;
        double bl = y - x + turn;
        double br = y + x - turn;

        // Normalize if any value is > 1
        double max = Math.max(1.0, Math.max(Math.abs(fl),
                Math.max(Math.abs(fr),
                        Math.max(Math.abs(bl), Math.abs(br)))));

        FL.setPower(fl / max);
        FR.setPower(fr / max);
        BL.setPower(bl / max);
        BR.setPower(br / max);
    }

    public void stop() {
        setDrivePowers(0, 0, 0);
    }
}

/*
after extends OpMode add
private MecanumDrive drive;
 */

/*
in init add
        drive = new MecanumDrive(hardwareMap);

 */

/*
In the loop of whatever teleOp you want to put this code into use this

if (gamepad1.rightBumperWasPressed()) {
    drive.toggleSpeed();
}

drive.setDrivePowers(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);

telemetry.addData("Drive Speed", drive.getSpeedMode());
 */
