package org.firstinspires.ftc.teamcode.AprilTag;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class LimelightTagTracker {

    private Limelight3A limelight;
    private Telemetry telemetry;

    private DcMotor leftFront, rightFront, leftRear, rightRear;

    private double turnKp = 0.03;
    private double driveKp = 0.01;
    private double desiredDistanceMeters = 10.50; //1050 cm

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        limelight = hwMap.get(Limelight3A.class, "cam");

        leftFront  = hwMap.get(DcMotor.class, "FL");
        rightFront = hwMap.get(DcMotor.class, "FR");
        leftRear   = hwMap.get(DcMotor.class, "BL");
        rightRear  = hwMap.get(DcMotor.class, "BR");

        limelight.pipelineSwitch(0); // AprilTag pipeline
        limelight.start();           // begin polling
    }

    public void trackTag() {
        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            stopDrive();
            telemetry.addData("Tag", "No tag detected");
            return;
        }

        double tx = result.getTx(); // horizontal offset

        Pose3D pose = result.getBotpose();
        double distanceMeters = pose.getPosition().z; // robot-to-tag distance

        double turnPower = tx * turnKp;

        double error = distanceMeters - desiredDistanceMeters;
        double drivePower = error * driveKp;

        double leftPower = drivePower + turnPower;
        double rightPower = drivePower - turnPower;

        setDrive(leftPower, rightPower);

        telemetry.addData("tx", tx);
        telemetry.addData("distance (m)", distanceMeters);
        telemetry.addData("drivePower", drivePower);
        telemetry.addData("turnPower", turnPower);
    }

    private void setDrive(double left, double right) {
        leftFront.setPower(left);
        leftRear.setPower(left);
        rightFront.setPower(right);
        rightRear.setPower(right);
    }

    public void stopDrive() {
        setDrive(0, 0);
    }
}