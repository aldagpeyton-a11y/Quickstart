package org.firstinspires.ftc.teamcode.BioBuzzSeasonCode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "FODpinpoint (Blocks to Java)")
public class PinpointFOD extends LinearOpMode {

    private DcMotor BL;
    private DcMotor FL;
    private GoBildaPinpointDriver pinpoint;
    private IMU imu;
    private DcMotor FR;
    private DcMotor BR;

    /**
     * This OpMode illustrates how to program your robot to drive field relative. This means
     * that the robot drives the direction you push the joystick regardless of the current orientation of the robot.
     *
     * This OpMode assumes that you have four mecanum wheels each on its own motor named:
     *  front_left_motor, front_right_motor, back_left_motor, back_right_motor
     *
     * and that the left motors are flipped such that when they turn clockwise the wheel moves backwards
     */
    @Override
    public void runOpMode() {
        BL = hardwareMap.get(DcMotor.class, "BL");
        FL = hardwareMap.get(DcMotor.class, "FL");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        imu = hardwareMap.get(IMU.class, "imu");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BR = hardwareMap.get(DcMotor.class, "BR");

        // Put initialization blocks here.
        BL.setDirection(DcMotor.Direction.REVERSE);
        FL.setDirection(DcMotor.Direction.REVERSE);
        // This uses RUN_USING_ENCODER to be more accurate.   If you don't have the encoder wires, you should remove these
        configurePinpoint();
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
        // Create a RevHubOrientationOnRobot object for use with an IMU in a REV Robotics Control
        // Hub or Expansion Hub, specifying the hub's orientation on the robot via the direction
        // that the REV Robotics logo is facing and the direction that the USB ports are facing.
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD, RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        waitForStart();
        if (opModeIsActive()) {
            // Put run blocks here.
            while (opModeIsActive()) {
                // Put loop blocks here.
                telemetry.addLine("Press A to reset Yaw");
                telemetry.addLine("Hold left bumper to drive in robot relative");
                telemetry.addLine("The left joystick sets the robot direction");
                telemetry.addLine("Moving the right joystick left and right turns the robot");
                telemetry.addData("RotationAngle", pinpoint.getHeading(AngleUnit.DEGREES));
                if (gamepad1.a) {
                    pinpoint.setHeading(0, AngleUnit.DEGREES);
                }
                if (gamepad1.left_bumper) {
                    drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
                } else {
                    drive_relative(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
                }
                pinpoint.update();
                telemetry.update();
            }
        }
    }

    /**
     * Configure the sensor.
     */
    private void configurePinpoint() {
        // Set the odometry pod positions relative to the point that you want the position to be measured from.
        //
        // The X pod offset refers to how far sideways from the tracking point the X (forward) odometry pod is.
        // Left of the center is a positive number, right of center is a negative number.
        //
        // The Y pod offset refers to how far forwards from the tracking point the Y (strafe) odometry pod is.
        // Forward of center is a positive number, backwards is a negative number.
        // These value are tuned for 3110-0002-0001 Product Insight #1.
        pinpoint.setOffsets(84, 168, DistanceUnit.MM);
        // Set the kind of pods used by your robot. If you're using goBILDA odometry pods, select either
        // the goBILDA_SWINGARM_POD, or the goBILDA_4_BAR_POD.
        // If you're using another kind of odometry pod, use the second setEncoderResolution and input the
        // number of ticks per unit of your odometry pod.
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // Set the direction that each of the two odometry pods count. The X (forward) pod should
        // increase when you move the robot forward. And the Y (strafe) pod should increase when
        // you move the robot to the left.
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        // Before running the robot, recalibrate the IMU. This needs to happen when the robot is stationary
        // The IMU will automatically calibrate when first powered on, but recalibrating before running
        // the robot is a good idea to ensure that the calibration is "good".
        // resetPosAndIMU will reset the position to 0,0,0 and also recalibrate the IMU.
        // This is recommended before you run your autonomous, as a bad initial calibration can cause
        // an incorrect starting value for x, y, and heading.
        pinpoint.resetPosAndIMU();
    }

    /**
     * This takes field relative, converts to field relative and drives the robot
     */
    private void drive_relative(float forward_relative, float right_relative, float rotate_relative) {
        double theta;
        double r;

        theta = Math.atan2(forward_relative, right_relative) / Math.PI * 180;
        r = Math.sqrt(forward_relative * forward_relative + right_relative * right_relative);
        theta = AngleUnit.DEGREES.normalize(theta - pinpoint.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Theta", theta);
        drive((float) (r * Math.sin(theta / 180 * Math.PI)), (float) (r * Math.cos(theta / 180 * Math.PI)), rotate_relative);
    }

    /**
     * Thanks to FTC16072 for sharing this code!
     */
    private void drive(float forward, float right, float rotate) {
        double maxPower;
        float frontLeftPower;
        float frontRightPower;
        float backRightPower;
        float backLeftPower;
        int maxSpeed;

        maxPower = 1;
        frontLeftPower = forward + right + rotate;
        frontRightPower = forward - (right + rotate);
        backRightPower = forward + (right - rotate);
        backLeftPower = forward - (right - rotate);
        // This is needed to make sure we don't pass > 1.0 to any wheel.
        // It allows us to keep all of the motors in proportion to what they should
        // be and not get clipped
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));
        // Change maxSpeed to be less than 1 for outreaches.  Do NOT change to be greater than 1
        maxSpeed = 1;
        FL.setPower(maxSpeed * (frontLeftPower / maxPower));
        FR.setPower(maxSpeed * (frontRightPower / maxPower));
        BL.setPower(maxSpeed * (backLeftPower / maxPower));
        BR.setPower(maxSpeed * (backRightPower / maxPower));
    }
}

