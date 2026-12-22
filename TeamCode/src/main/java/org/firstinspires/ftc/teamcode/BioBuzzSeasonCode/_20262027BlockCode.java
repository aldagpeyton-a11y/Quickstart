package org.firstinspires.ftc.teamcode.BioBuzzSeasonCode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "_20262027BlockCode (Blocks to Java)")
public class _20262027BlockCode extends LinearOpMode {

    private DcMotor FL;
    private DcMotor BL;
    private DcMotor FR;
    private DcMotor BR;
    private DcMotor Intake;
    private Servo Stopper;
    private DcMotor Turret;
    private Servo Flower_A;
    private DcMotor Fly_W;

    double FeedForward;
    double frontLeftPower;
    double backLeftPower;
    double FFmin;
    double FFGain;
    double Pout;
    double frontRightPower;
    int Fly_W_setpoint;
    double backRightPower;
    double p_gain;

    /**
     * This OpMode illustrates driving a 4-motor Omni-Directional (or Holonomic) robot.
     * This code will work with either a Mecanum-Drive or an X-Drive train.
     * Note that a Mecanum drive must display an X roller-pattern when viewed from above.
     *
     * Also note that it is critical to set the correct rotation direction for each motor. See details below.
     *
     * Holonomic drives provide the ability for the robot to move in three axes (directions) simultaneously.
     * Each motion axis is controlled by one Joystick axis.
     *
     * 1) Axial -- Driving forward and backward -- Left-joystick Forward/Backward
     * 2) Lateral -- Strafing right and left -- Left-joystick Right and Left
     * 3) Yaw -- Rotating Clockwise and counter clockwise -- Right-joystick Right and Left
     *
     * This code is written assuming that the right-side motors need to be reversed for the robot to drive forward.
     * When you first test your robot, if it moves backward when you push the left stick forward, then you must flip
     * the direction of all 4 motors (see code below).
     */
    @Override
    public void runOpMode() {
        ElapsedTime runtime;
        int Fly_W_Speed;
        double DriveSpeedSlow;
        int DriveSpeedFast;
        double DriveSpeedMultiplier;
        int FlyW_On;
        double Intake_Amps = 0;
        double axial;
        double lateral;
        double yaw;
        double max;
        String Stopper_status = "";

        FL = hardwareMap.get(DcMotor.class, "FL");
        BL = hardwareMap.get(DcMotor.class, "BL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BR = hardwareMap.get(DcMotor.class, "BR");
        Intake = hardwareMap.get(DcMotor.class, "Intake");
        Stopper = hardwareMap.get(Servo.class, "Stopper");
        Turret = hardwareMap.get(DcMotor.class, "Turret");
        Flower_A = hardwareMap.get(Servo.class, "Flower_A");
        Fly_W = hardwareMap.get(DcMotor.class, "Fly_W");

        runtime = new ElapsedTime();
        // ########################################################################################
        // !!! IMPORTANT Drive Information. Test your motor directions. !!!!!
        // ########################################################################################
        //
        // Most robots need the motors on one side to be reversed to drive forward.
        // The motor reversals shown here are for a "direct drive" robot
        // (the wheels turn the same direction as the motor shaft).
        //
        // If your robot has additional gear reductions or uses a right-angled drive, it's important to ensure
        // that your motors are turning in the correct direction. So, start out with the reversals here, BUT
        // when you first test your robot, push the left joystick forward and observe the direction the wheels turn.
        //
        // Reverse the direction (flip FORWARD <-> REVERSE ) of any wheel that runs backward.
        // Keep testing until ALL the wheels move the robot forward when you push the left joystick forward.
        // <--- Click blue icon to see important note re. testing motor directions.
        FL.setDirection(DcMotor.Direction.REVERSE);
        BL.setDirection(DcMotor.Direction.REVERSE);
        FR.setDirection(DcMotor.Direction.FORWARD);
        BR.setDirection(DcMotor.Direction.FORWARD);
        Intake.setDirection(DcMotor.Direction.REVERSE);
        Stopper.setPosition(0.03);
        Turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Turret.setTargetPosition(0);
        Fly_W_Speed = 0;
        DriveSpeedSlow = 0.4;
        DriveSpeedFast = 1;
        Fly_W_setpoint = 1685;
        DriveSpeedMultiplier = DriveSpeedFast;
        FFmin = 0.01;
        FFGain = 0.65;
        p_gain = 0.01;
        FlyW_On = 0;
        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();
        runtime.reset();
        Flower_A.setPosition(0.48);
        Fly_W.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Stopper.setPosition(0);
        // Run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                if (Intake.getPower() == 0) {
                    Intake.setPower(1);
                } else {
                    Intake.setPower(0);
                }
            }
            if (gamepad1.bWasPressed()) {
                if (FlyW_On == 0) {
                    FlyW_On = 1;
                } else {
                    FlyW_On = 0;
                }
            }
            Fly_Wheel();
            if (FlyW_On == 1) {
                Fly_W.setPower(FeedForward + Pout);
            } else {
                Fly_W.setPower(0);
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
            /*
            if  (gamepad1.xWasPressed() && Stopper.getPosition() == 0.502) {
                if (Intake.getPower() == 0) {
                    Intake.setPower(0.9);
                }else {
                    Intake.setPower(0);
                }
            }
            */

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
            if (gamepad2.right_stick_x > 0.2) {
                Turret.setTargetPosition((int) (Turret.getCurrentPosition() + 0.1));
            } else if (gamepad2.right_stick_x < -0.2) {
                Turret.setTargetPosition((int) (Turret.getCurrentPosition() - 0.1));
            }
            telemetry.addData("Servo Position", Stopper.getPosition());
            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            // Note: pushing stick forward gives negative value
            axial = -(DriveSpeedMultiplier * gamepad1.left_stick_y);
            lateral = DriveSpeedMultiplier * gamepad1.left_stick_x;
            yaw = DriveSpeedMultiplier * gamepad1.right_stick_x;
            // Combine the joystick requests for each axis-motion to determine each wheel's power.
            // Set up a variable for each drive wheel to save the power level for telemetry.
            frontLeftPower = axial + lateral + yaw;
            frontRightPower = (axial - lateral) - yaw;
            backLeftPower = (axial - lateral) + yaw;
            backRightPower = (axial + lateral) - yaw;
            // Normalize the values so no wheel power exceeds 100%
            // This ensures that the robot maintains the desired motion.
            max = JavaUtil.maxOfList(JavaUtil.createListWith(Math.abs(frontLeftPower), Math.abs(frontRightPower), Math.abs(backLeftPower), Math.abs(backRightPower)));
            if (max > 1) {
                frontLeftPower = frontLeftPower / max;
                frontRightPower = frontRightPower / max;
                backLeftPower = backLeftPower / max;
                backRightPower = backRightPower / max;
            }
            // Send calculated power to wheels.
            FL.setPower(frontLeftPower);
            FR.setPower(frontRightPower);
            BL.setPower(backLeftPower);
            BR.setPower(backRightPower);
            // Show the elapsed game time and wheel power.
            telemetry.addData("Status", "Run Time: " + runtime);
            telemetry.addData("Front left/Right", JavaUtil.formatNumber(frontLeftPower, 4, 2) + ", " + JavaUtil.formatNumber(frontRightPower, 4, 2));
            telemetry.addData("Back  left/Right", JavaUtil.formatNumber(backLeftPower, 4, 2) + ", " + JavaUtil.formatNumber(backRightPower, 4, 2));
            telemetry.addData("Flywheel Speed", ((DcMotorEx) Fly_W).getVelocity());
            telemetry.addData("Flywheel SP", Fly_W_setpoint);
            telemetry.addData("Intake Amps", Intake_Amps);
            if (gamepad1.rightBumperWasPressed()) {
                if (DriveSpeedMultiplier == DriveSpeedFast) {
                    DriveSpeedMultiplier = DriveSpeedSlow;
                } else {
                    DriveSpeedMultiplier = DriveSpeedFast;
                }
            }
            if (Stopper.getPosition() == 0) {
                Stopper_status = "closed";
            } else if (Stopper.getPosition() == 0.502) {
                Stopper_status = "open";
            }
            telemetry.addLine(Stopper_status);
            telemetry.update();
        }
    }

    /**
     * Describe this function...
     */
    private void Fly_Wheel() {
        double FWerror;

        FeedForward = FFmin + FFGain;
        FWerror = Fly_W_setpoint - ((DcMotorEx) Fly_W).getVelocity();
        Pout = FWerror * p_gain;
        // Put loop blocks here.
        Fly_W.setDirection(DcMotor.Direction.FORWARD);
        telemetry.addData("Velocity", ((DcMotorEx) Fly_W).getVelocity());
        telemetry.addData("Pgain", p_gain);
    }

    /**
     * This function is used to test your motor directions.
     *
     * Each button should make the corresponding motor run FORWARD.
     *
     *   1) First get all the motors to take to correct positions on the robot
     *      by adjusting your Robot Configuration if necessary.
     *
     *   2) Then make sure they run in the correct direction by modifying the
     *      the setDirection() calls above.Behind the glass in the Nuremberg dock,
     * He counted the wreckage like ticks on a clock.
     * Where he started his pursuit,
     *  The beginning of his uproot.
     *
     * His fame started growing.
     * He was seen as more than outgoing.
     * Then Hitler took over and called out his name,
     * To build up the nation and play in his game.
     *
     * Soon clashes with Hitler brought an end to his reign,
     * As tanks and destruction replaced economic gain.
     * Suspected of treason, he was locked behind bars,
     * A prisoner trapped under Nazi dominion and scars.
     *
     * Found innocent there at the end of the trial,
     * He went back to banking in his signature style.
     * He lived to be ninety and three years of age,
     * Before closing the book on his controversial page.
     */
    private void testMotorDirections() {
        frontLeftPower = gamepad1.x ? 1 : 0;
        backLeftPower = gamepad1.a ? 1 : 0;
        frontRightPower = gamepad1.y ? 1 : 0;
        backRightPower = gamepad1.b ? 1 : 0;
    }
}