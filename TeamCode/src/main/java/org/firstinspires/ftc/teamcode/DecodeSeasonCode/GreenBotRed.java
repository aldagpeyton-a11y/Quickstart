package org.firstinspires.ftc.teamcode.DecodeSeasonCode;
/*
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp
@Disabled

public class GreenBotRed extends LinearOpMode {

    private DcMotor FL;
    private DcMotor FR;
    private DcMotor BL;
    private DcMotor BR;
    private Servo Loader;
    private Servo Revolver;
    private ColorSensor CS_REV_ColorRangeSensor;
    private DcMotor Intake;
    private Servo kickstand1;
    private Servo kickstand2;
    private DcMotor FlyW;
    private final Pose shootClose = new Pose(86.38532110091742, 86.47339449541285, Math.toRadians(223));
    private final Pose shootFar = new Pose(86.85920577617323, 13.411552346570405, Math.toRadians(239));

    double CS_Distance;
    ElapsedTime runtime;
    double frontLeftPower;
    double backLeftPower;
    int shooting_steps;
    double frontRightPower;
    int p1_color;
    int Ordered_Shooting_Steps_232;
    double backRightPower;
    int Ordered_Shooting_Steps_212;
    int Ordered_Shooting_Steps_222;
    int intake_steps;
    double Revolver_intake_p2;
    int Fly_W_Speed;
    ElapsedTime Ordered_Shooting_Timer_23;
    int p2_color;
    ElapsedTime Ordered_Shooting_Timer_21;
    ElapsedTime Ordered_Shooting_Timer_22;
    double DriveSpeedMultiplier;
    ElapsedTime shooting_timer;
    double Revolver_launch_p2;
    ElapsedTime intake_timer;
    int p3_color;
    double Revolver_launch_p1;
    double Revolver_intake_p3;
    double Revolver_launch_p3;
    double Revolver_intake_p1;
    int April_Tag;
    int Ordered_Shooting;
    int kick_stand_1_down;
    double kick_stand_1_up;
    int kick_stand_2_down;
    double kick_stand_2_up;
    double DriveSpeedSlow;
    int DriveSpeedFast;
    int Intake_Postion;
    Pose shoot;
    Follower follower;

    /**
     * Describe this function...
     */
/*
    private void Tire_code() {
        double axial;
        double lateral;
        double yaw;
        double max;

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
    }

    /**
     * This Function makes the revolver and tiny arm basicaly all atonumouse with a push of a button
     */
/*
    private void shooting_sequence() {
        // Put loop blocks here.
        if (shooting_steps == 1 && shooting_timer.milliseconds() >= 2800) {
            shooting_steps = 2;
            Loader.setPosition(0.47);
            p1_color = 0;
            shooting_timer.reset();
        }
        if (shooting_steps == 2 && shooting_timer.milliseconds() >= 600) {
            shooting_steps = 3;
            Loader.setPosition(0.77);
            shooting_timer.reset();
        }
        if (shooting_steps == 3 && shooting_timer.milliseconds() >= 600) {
            Revolver.setPosition(Revolver_launch_p2);
            shooting_timer.reset();
            if (p2_color != 0) {
                shooting_steps = 4;
            } else {
                shooting_steps = 6;
            }
        }
        if (shooting_steps == 4 && shooting_timer.milliseconds() >= 850) {
            shooting_steps = 5;
            Loader.setPosition(0.48);
            p2_color = 0;
            shooting_timer.reset();
        }
        if (shooting_steps == 5 && shooting_timer.milliseconds() >= 600) {
            shooting_steps = 6;
            Loader.setPosition(0.77);
            shooting_timer.reset();
        }
        if (shooting_steps == 6 && shooting_timer.milliseconds() >= 600) {
            shooting_steps = 7;
            Revolver.setPosition(Revolver_launch_p3);
            shooting_timer.reset();
            if (p3_color != 0) {
                shooting_steps = 7;
            } else {
                shooting_steps = 0;
            }
        }
        if (shooting_steps == 7 && shooting_timer.milliseconds() >= 850) {
            shooting_steps = 8;
            Loader.setPosition(0.48);
            p3_color = 0;
            shooting_timer.reset();
        }
        if (shooting_steps == 8 && shooting_timer.milliseconds() >= 600) {
            shooting_steps = 0;
            Loader.setPosition(0.77);
            shooting_timer.reset();
        }
    }

    /**
     * Describe this function...
     */
/*
    private void Intake_sequence() {
        CS_Distance = ((DistanceSensor) CS_REV_ColorRangeSensor).getDistance(DistanceUnit.CM);
        if (intake_steps == 1 && intake_timer.milliseconds() >= 1500) {
            if (CS_REV_ColorRangeSensor.blue() > CS_REV_ColorRangeSensor.green() && CS_Distance <= 4.7) {
                p1_color = 2;
            }
            if (CS_REV_ColorRangeSensor.green() > CS_REV_ColorRangeSensor.blue() && CS_Distance <= 4.7) {
                p1_color = 1;
            }
            if (p1_color != 0) {
                intake_steps = 2;
            }
        }
        if (intake_steps == 2) {
            Revolver.setPosition(Revolver_intake_p2);
            intake_timer.reset();
            intake_steps = 3;
        }
        if (intake_steps == 3 && intake_timer.milliseconds() >= 600) {
            if (CS_REV_ColorRangeSensor.blue() > CS_REV_ColorRangeSensor.green() && CS_Distance <= 4.7) {
                p3_color = 2;
            }
            if (CS_REV_ColorRangeSensor.green() > CS_REV_ColorRangeSensor.blue() && CS_Distance <= 4.7) {
                p3_color = 1;
            }
            if (p3_color != 0) {
                intake_steps = 4;
            }
        }
        if (intake_steps == 4) {
            Revolver.setPosition(Revolver_intake_p3);
            intake_timer.reset();
            intake_steps = 5;
        }
        if (intake_steps == 5 && intake_timer.milliseconds() >= 600) {
            if (CS_REV_ColorRangeSensor.blue() > CS_REV_ColorRangeSensor.green() && CS_Distance <= 4.7) {
                p2_color = 2;
            }
            if (CS_REV_ColorRangeSensor.green() > CS_REV_ColorRangeSensor.blue() && CS_Distance <= 4.7) {
                p2_color = 1;
            }
            if (p2_color != 0) {
                Intake.setPower(0);
                intake_steps = 0;
            }
        }
    }

    /**
     * Describe this function...
     */
/*
    private void Telemetry2() {
        telemetry.addData("Kick stand position 1", kickstand1.getPosition());
        telemetry.addData("Kick stand position 2", kickstand2.getPosition());
        telemetry.addData("Revolver Postion", Revolver.getPosition());
        telemetry.addData("Fly Wheel Speed", Fly_W_Speed);
        telemetry.addData("Intake Steps", intake_steps);
        telemetry.addData("Shooting Steps", shooting_steps);
        // If this color sensor also has a distance sensor, display the measured distance.
        // Note that the reported distance is only useful at very close
        // range, and is impacted by ambient light and surface reflectivity.
        telemetry.addData("Distance (cm)", Double.parseDouble(JavaUtil.formatNumber(CS_Distance, 3)));
        telemetry.addData("Red", CS_REV_ColorRangeSensor.red());
        telemetry.addData("Green", CS_REV_ColorRangeSensor.green());
        telemetry.addData("Blue", CS_REV_ColorRangeSensor.blue());
        telemetry.addData("p1 color", p1_color);
        telemetry.addData("p2 color", p2_color);
        telemetry.addData("p3 color", p3_color);
        telemetry.addData("Ordered Shooting", Ordered_Shooting);
        telemetry.addData("Order Shooting Steps 21", Ordered_Shooting_Steps_212);
        telemetry.addData("Order Shooting Steps 22", Ordered_Shooting_Steps_222);
        telemetry.addData("Order Shooting Steps 23", Ordered_Shooting_Steps_232);
        telemetry.addData("April Tag", April_Tag);
    }

    /**
     * Describe this function...
     */
/*
    private void Ordered_Shooting_Steps_23() {
        if (Ordered_Shooting_Steps_232 == 1 && Ordered_Shooting_Timer_23.milliseconds() >= 2800) {
            Loader.setPosition(0.48);
            if (Revolver.getPosition() <= Revolver_launch_p1 + 0.001 && Revolver.getPosition() >= Revolver_launch_p1 - 0.001) {
                p1_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p2 + 0.001 && Revolver.getPosition() >= Revolver_launch_p2 - 0.001) {
                p2_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p3 + 0.001 && Revolver.getPosition() >= Revolver_launch_p3 - 0.001) {
                p3_color = 0;
            }
            Ordered_Shooting_Steps_232 = 2;
            Ordered_Shooting_Timer_23.reset();
        }
        if (Ordered_Shooting_Steps_232 == 2 && Ordered_Shooting_Timer_23.milliseconds() >= 600) {
            Loader.setPosition(0.77);
            Ordered_Shooting_Steps_232 = 3;
            Ordered_Shooting_Timer_23.reset();
        }
        if (Ordered_Shooting_Steps_232 == 3 && Ordered_Shooting_Timer_23.milliseconds() >= 1000) {
            if (p1_color == 2) {
                Revolver.setPosition(Revolver_launch_p1);
            }
            if (p2_color == 2) {
                Revolver.setPosition(Revolver_launch_p2);
            }
            if (p3_color == 2) {
                Revolver.setPosition(Revolver_launch_p3);
            }
            Ordered_Shooting_Steps_232 = 4;
            Ordered_Shooting_Timer_23.reset();
        }
        if (Ordered_Shooting_Steps_232 == 4 && Ordered_Shooting_Timer_23.milliseconds() >= 1500) {
            Loader.setPosition(0.48);
            if (Revolver.getPosition() <= Revolver_launch_p1 + 0.001 && Revolver.getPosition() >= Revolver_launch_p1 - 0.001) {
                p1_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p2 + 0.001 && Revolver.getPosition() >= Revolver_launch_p2 - 0.001) {
                p2_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p3 + 0.001 && Revolver.getPosition() >= Revolver_launch_p3 - 0.001) {
                p3_color = 0;
            }
            Ordered_Shooting_Steps_232 = 5;
            Ordered_Shooting_Timer_23.reset();
        }
        if (Ordered_Shooting_Steps_232 == 5 && Ordered_Shooting_Timer_23.milliseconds() >= 600) {
            Loader.setPosition(0.77);
            Ordered_Shooting_Steps_232 = 6;
            Ordered_Shooting_Timer_23.reset();
        }
        if (Ordered_Shooting_Steps_232 == 6 && Ordered_Shooting_Timer_23.milliseconds() >= 1000) {
            if (p1_color == 1) {
                Revolver.setPosition(Revolver_launch_p1);
            }
            if (p2_color == 1) {
                Revolver.setPosition(Revolver_launch_p2);
            }
            if (p3_color == 1) {
                Revolver.setPosition(Revolver_launch_p3);
            }
            Ordered_Shooting_Steps_232 = 7;
            Ordered_Shooting_Timer_23.reset();
        }
        if (Ordered_Shooting_Steps_232 == 7 && Ordered_Shooting_Timer_23.milliseconds() >= 1500) {
            Loader.setPosition(0.48);
            if (Revolver.getPosition() <= Revolver_launch_p1 + 0.001 && Revolver.getPosition() >= Revolver_launch_p1 - 0.001) {
                p1_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p2 + 0.001 && Revolver.getPosition() >= Revolver_launch_p2 - 0.001) {
                p2_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p3 + 0.001 && Revolver.getPosition() >= Revolver_launch_p3 - 0.001) {
                p3_color = 0;
            }
            Ordered_Shooting_Steps_232 = 8;
            Ordered_Shooting_Timer_23.reset();
        }
        if (Ordered_Shooting_Steps_232 == 8 && Ordered_Shooting_Timer_23.milliseconds() >= 600) {
            Loader.setPosition(0.77);
            Ordered_Shooting_Steps_232 = 0;
            Ordered_Shooting_Timer_23.reset();
        }
    }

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
/*
    @Override
    public void runOpMode() {
        FL = hardwareMap.get(DcMotor.class, "FL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BL = hardwareMap.get(DcMotor.class, "BL");
        BR = hardwareMap.get(DcMotor.class, "BR");
        Loader = hardwareMap.get(Servo.class, "Loader");
        Revolver = hardwareMap.get(Servo.class, "Revolver");
        CS_REV_ColorRangeSensor = hardwareMap.get(ColorSensor.class, "CS");
        Intake = hardwareMap.get(DcMotor.class, "Intake");
        kickstand1 = hardwareMap.get(Servo.class, "kick stand 1");
        kickstand2 = hardwareMap.get(Servo.class, "kick stand 2");
        FlyW = hardwareMap.get(DcMotor.class, "Fly W");

        Initialization();
        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();
        runtime.reset();

        // Run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            Tire_code();
            // April Tag
            if (gamepad2.circleWasPressed()) {
                if (April_Tag == 21) {
                    April_Tag = April_Tag + 1;
                } else {
                    if (April_Tag == 22) {
                        April_Tag = April_Tag + 1;
                    } else {
                        if (April_Tag == 23) {
                            April_Tag = April_Tag - 2;
                        }
                    }
                }
            }
            // Fly wheel code
            if (gamepad2.dpadRightWasPressed()) {
                if (Fly_W_Speed == 1500 && shoot == shootClose) {
                    Fly_W_Speed = 1700;
                    shoot = shootFar;
                } else {
                    Fly_W_Speed = 1500;
                    shoot = shootClose;
                }
            }
            // Intake code
            if (gamepad2.crossWasPressed()) {
                if (Intake.getPower() == 0) {
                    Intake.setPower(-0.2);
                } else {
                    Intake.setPower(0);
                }
            }
            // Kick stand
            if (gamepad1.aWasPressed()) {
                if (kickstand1.getPosition() == kick_stand_1_down && kickstand2.getPosition() == kick_stand_2_down) {
                    kickstand2.setPosition(kick_stand_2_up);
                    kickstand1.setPosition(kick_stand_1_up);
                } else {
                    kickstand1.setPosition(kick_stand_1_down);
                    kickstand2.setPosition(kick_stand_2_down);
                }
            }
            // Revolver launch code
            if (shooting_steps == 0 && Ordered_Shooting_Steps_212 == 0 && Ordered_Shooting_Steps_222 == 0 && Ordered_Shooting_Steps_232 == 0 && gamepad2.triangleWasPressed()) {
                if (Ordered_Shooting == 1) {
                    if (April_Tag == 21) {
                        Ordered_Shooting_Steps_212 = 1;
                        if (p1_color == 1) {
                            Revolver.setPosition(Revolver_launch_p1);
                        } else {
                            if (p2_color == 1) {
                                Revolver.setPosition(Revolver_launch_p2);
                            } else {
                                if (p3_color == 1) {
                                    Revolver.setPosition(Revolver_launch_p3);
                                }
                            }
                        }
                        Ordered_Shooting_Timer_21.reset();
                    } else if (April_Tag == 23) {
                        Ordered_Shooting_Steps_232 = 1;
                        if (p1_color == 2) {
                            Revolver.setPosition(Revolver_launch_p1);
                        } else {
                            if (p2_color == 2) {
                                Revolver.setPosition(Revolver_launch_p2);
                            } else {
                                if (p3_color == 2) {
                                    Revolver.setPosition(Revolver_launch_p3);
                                }
                            }
                        }
                        Ordered_Shooting_Timer_23.reset();
                    } else {
                        if (April_Tag == 22) {
                            Ordered_Shooting_Steps_222 = 1;
                            if (p1_color == 2) {
                                Revolver.setPosition(Revolver_launch_p1);
                            } else {
                                if (p2_color == 2) {
                                    Revolver.setPosition(Revolver_launch_p2);
                                } else {
                                    if (p3_color == 2) {
                                        Revolver.setPosition(Revolver_launch_p3);
                                    }
                                }
                            }
                            Ordered_Shooting_Timer_22.reset();
                        }
                    }
                } else {
                    if (shooting_steps == 0) {
                        Revolver.setPosition(Revolver_launch_p1);
                        shooting_timer.reset();
                        if (p1_color != 0) {
                            shooting_steps = 1;
                        } else {
                            shooting_steps = 3;
                        }
                    }
                }
            }
            if ((Ordered_Shooting_Steps_222 != 0 || shooting_steps != 0 || Ordered_Shooting_Steps_212 != 0 || Ordered_Shooting_Steps_232 != 0) && gamepad2.triangleWasPressed()) {
                shooting_steps = 0;
                Ordered_Shooting_Steps_212 = 0;
                Ordered_Shooting_Steps_222 = 0;
                Ordered_Shooting_Steps_232 = 0;
                Loader.setPosition(0.77);
            }
            if (gamepad2.leftBumperWasPressed()) {
                if (Ordered_Shooting == 0) {
                    Ordered_Shooting = 1;
                } else {
                    Ordered_Shooting = 0;
                }
            }
            if (shooting_steps >= 1) {
                shooting_sequence();
                Intake_Postion = 0;
            }
            if (Ordered_Shooting_Steps_212 >= 1) {
                Ordered_Shooting_Steps_21();
                Intake_Postion = 0;
            }
            if (Ordered_Shooting_Steps_222 >= 1) {
                Ordered_Shooting_Steps_22();
                Intake_Postion = 0;
            }
            if (Ordered_Shooting_Steps_232 >= 1) {
                Ordered_Shooting_Steps_23();
                Intake_Postion = 0;
            }
            // Revolver intake code
            if (intake_steps == 0 && gamepad2.squareWasPressed()) {
                intake_steps = 1;
                Loader.setPosition(0.77);
                Revolver.setPosition(Revolver_intake_p1);
                Intake.setPower(0.9);
                intake_timer.reset();
            }
            if (intake_steps >= 1) {
                Intake_sequence();
            }
            if (intake_steps != 0 && gamepad2.squareWasPressed()) {
                intake_steps = 0;
                Intake.setPower(0);
            }
            if (gamepad1.leftBumperWasPressed()) {
                if (FL.getDirection().equals(DcMotor.Direction.REVERSE) && BL.getDirection().equals(DcMotor.Direction.REVERSE) && FR.getDirection().equals(DcMotor.Direction.FORWARD) && BR.getDirection().equals(DcMotor.Direction.FORWARD)) {
                    FL.setDirection(DcMotor.Direction.FORWARD);
                    BL.setDirection(DcMotor.Direction.FORWARD);
                    FR.setDirection(DcMotor.Direction.REVERSE);
                    BR.setDirection(DcMotor.Direction.REVERSE);
                } else {
                    FL.setDirection(DcMotor.Direction.REVERSE);
                    BL.setDirection(DcMotor.Direction.REVERSE);
                    FR.setDirection(DcMotor.Direction.FORWARD);
                    BR.setDirection(DcMotor.Direction.FORWARD);
                }
            }
            if (shooting_steps >= 1 || Ordered_Shooting_Steps_212 >= 1 || Ordered_Shooting_Steps_222 >= 1 || Ordered_Shooting_Steps_232 >= 1) {
                ((DcMotorEx) FlyW).setVelocity(Fly_W_Speed);
            } else {
                ((DcMotorEx) FlyW).setVelocity(0);
            }
            if (gamepad1.rightBumperWasPressed()) {
                if (DriveSpeedMultiplier == DriveSpeedFast) {
                    DriveSpeedMultiplier = DriveSpeedSlow;
                } else {
                    DriveSpeedMultiplier = DriveSpeedFast;
                }
            }
            Telemetry2();
            telemetry.update();
        }
    }

    /**
     * Describe this function...
     */
/*
    private void Initialization() {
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
        FlyW.setDirection(DcMotor.Direction.FORWARD);
        Intake.setDirection(DcMotor.Direction.REVERSE);
        FlyW.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Revolver_intake_p1 = 0.134;
        Revolver_intake_p2 = 0.07;
        Revolver_intake_p3 = 0;
        Revolver_launch_p1 = 0.015;
        Revolver_launch_p2 = 0.087;
        Revolver_launch_p3 = 0.1569;
        kick_stand_1_down = 0;
        kick_stand_1_up = 0.85;
        kick_stand_2_down = 1;
        kick_stand_2_up = 0.2;
        DriveSpeedSlow = 0.4;
        DriveSpeedFast = 1;
        DriveSpeedMultiplier = DriveSpeedFast;
        Fly_W_Speed = 1500;
        shoot = shootClose;
        Intake_Postion = 0;
        shooting_steps = 0;
        shooting_timer = new ElapsedTime();
        intake_steps = 0;
        intake_timer = new ElapsedTime();
        p1_color = 0;
        p2_color = 0;
        p3_color = 0;
        April_Tag = 23;
        Ordered_Shooting = 0;
        Ordered_Shooting_Steps_212 = 0;
        Ordered_Shooting_Timer_21 = new ElapsedTime();
        Ordered_Shooting_Steps_222 = 0;
        Ordered_Shooting_Timer_22 = new ElapsedTime();
        Ordered_Shooting_Steps_232 = 0;
        Ordered_Shooting_Timer_23 = new ElapsedTime();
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
     *      the setDirection() calls above.
     */
/*
    private void testMotorDirections() {
        frontLeftPower = gamepad1.x ? 1 : 0;
        backLeftPower = gamepad1.a ? 1 : 0;
        frontRightPower = gamepad1.y ? 1 : 0;
        backRightPower = gamepad1.b ? 1 : 0;
    }

    /**
     * Describe this function...
     */
/*
    private void Ordered_Shooting_Steps_21() {
        if (Ordered_Shooting_Steps_212 == 1 && Ordered_Shooting_Timer_21.milliseconds() >= 2800) {
            Loader.setPosition(0.48);
            if (Revolver.getPosition() <= Revolver_launch_p1 + 0.001 && Revolver.getPosition() >= Revolver_launch_p1 - 0.001) {
                p1_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p2 + 0.001 && Revolver.getPosition() >= Revolver_launch_p2 - 0.001) {
                p2_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p3 + 0.001 && Revolver.getPosition() >= Revolver_launch_p3 - 0.001) {
                p3_color = 0;
            }
            Ordered_Shooting_Steps_212 = 2;
            Ordered_Shooting_Timer_21.reset();
        }
        if (Ordered_Shooting_Steps_212 == 2 && Ordered_Shooting_Timer_21.milliseconds() >= 600) {
            Loader.setPosition(0.77);
            Ordered_Shooting_Steps_212 = 3;
            Ordered_Shooting_Timer_21.reset();
        }
        if (Ordered_Shooting_Steps_212 == 3 && Ordered_Shooting_Timer_21.milliseconds() >= 1000) {
            if (p1_color == 0) {
                Revolver.setPosition(Revolver_launch_p2);
            }
            if (p2_color == 0) {
                Revolver.setPosition(Revolver_launch_p1);
            }
            if (p3_color == 0) {
                Revolver.setPosition(Revolver_launch_p2);
            }
            Ordered_Shooting_Steps_212 = 4;
            Ordered_Shooting_Timer_21.reset();
        }
        if (Ordered_Shooting_Steps_212 == 4 && Ordered_Shooting_Timer_21.milliseconds() >= 600) {
            Loader.setPosition(0.48);
            if (Revolver.getPosition() <= Revolver_launch_p1 + 0.001 && Revolver.getPosition() >= Revolver_launch_p1 - 0.001) {
                p1_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p2 + 0.001 && Revolver.getPosition() >= Revolver_launch_p2 - 0.001) {
                p2_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p3 + 0.001 && Revolver.getPosition() >= Revolver_launch_p3 - 0.001) {
                p3_color = 0;
            }
            Ordered_Shooting_Steps_212 = 5;
            Ordered_Shooting_Timer_21.reset();
        }
        if (Ordered_Shooting_Steps_212 == 5 && Ordered_Shooting_Timer_21.milliseconds() >= 600) {
            Loader.setPosition(0.77);
            Ordered_Shooting_Steps_212 = 6;
            Ordered_Shooting_Timer_21.reset();
        }
        if (Ordered_Shooting_Steps_212 == 6 && Ordered_Shooting_Timer_21.milliseconds() >= 1000) {
            if (p1_color == 0 && p2_color == 0) {
                Revolver.setPosition(Revolver_launch_p3);
            }
            if (p3_color == 0 && p2_color == 0) {
                Revolver.setPosition(Revolver_launch_p1);
            }
            Ordered_Shooting_Steps_212 = 7;
            Ordered_Shooting_Timer_21.reset();
        }
        if (Ordered_Shooting_Steps_212 == 7 && Ordered_Shooting_Timer_21.milliseconds() >= 600) {
            Loader.setPosition(0.48);
            if (Revolver.getPosition() <= Revolver_launch_p1 + 0.001 && Revolver.getPosition() >= Revolver_launch_p1 - 0.001) {
                p1_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p2 + 0.001 && Revolver.getPosition() >= Revolver_launch_p2 - 0.001) {
                p2_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p3 + 0.001 && Revolver.getPosition() >= Revolver_launch_p3 - 0.001) {
                p3_color = 0;
            }
            Ordered_Shooting_Steps_212 = 8;
            Ordered_Shooting_Timer_21.reset();
        }
        if (Ordered_Shooting_Steps_212 == 8 && Ordered_Shooting_Timer_21.milliseconds() >= 600) {
            Loader.setPosition(0.77);
            Ordered_Shooting_Steps_212 = 0;
            Ordered_Shooting_Timer_21.reset();
        }
    }

    /**
     * Describe this function...
     */
/*
    private void Ordered_Shooting_Steps_22() {
        if (Ordered_Shooting_Steps_222 == 1 && Ordered_Shooting_Timer_22.milliseconds() >= 2800) {
            Loader.setPosition(0.48);
            if (Revolver.getPosition() <= Revolver_launch_p1 + 0.001 && Revolver.getPosition() >= Revolver_launch_p1 - 0.001) {
                p1_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p2 + 0.001 && Revolver.getPosition() >= Revolver_launch_p2 - 0.001) {
                p2_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p3 + 0.001 && Revolver.getPosition() >= Revolver_launch_p3 - 0.001) {
                p3_color = 0;
            }
            Ordered_Shooting_Steps_222 = 2;
            Ordered_Shooting_Timer_22.reset();
        }
        if (Ordered_Shooting_Steps_222 == 2 && Ordered_Shooting_Timer_22.milliseconds() >= 600) {
            Loader.setPosition(0.77);
            Ordered_Shooting_Steps_222 = 3;
            Ordered_Shooting_Timer_22.reset();
        }
        if (Ordered_Shooting_Steps_222 == 3 && Ordered_Shooting_Timer_22.milliseconds() >= 1000) {
            if (p1_color == 1) {
                Revolver.setPosition(Revolver_launch_p1);
            }
            if (p2_color == 1) {
                Revolver.setPosition(Revolver_launch_p2);
            }
            if (p3_color == 1) {
                Revolver.setPosition(Revolver_launch_p3);
            }
            Ordered_Shooting_Steps_222 = 4;
            Ordered_Shooting_Timer_22.reset();
        }
        if (Ordered_Shooting_Steps_222 == 4 && Ordered_Shooting_Timer_22.milliseconds() >= 800) {
            Loader.setPosition(0.48);
            if (Revolver.getPosition() <= Revolver_launch_p1 + 0.001 && Revolver.getPosition() >= Revolver_launch_p1 - 0.001) {
                p1_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p2 + 0.001 && Revolver.getPosition() >= Revolver_launch_p2 - 0.001) {
                p2_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p3 + 0.001 && Revolver.getPosition() >= Revolver_launch_p3 - 0.001) {
                p3_color = 0;
            }
            Ordered_Shooting_Steps_222 = 5;
            Ordered_Shooting_Timer_22.reset();
        }
        if (Ordered_Shooting_Steps_222 == 5 && Ordered_Shooting_Timer_22.milliseconds() >= 600) {
            Loader.setPosition(0.77);
            Ordered_Shooting_Steps_222 = 6;
            Ordered_Shooting_Timer_22.reset();
        }
        if (Ordered_Shooting_Steps_222 == 6 && Ordered_Shooting_Timer_22.milliseconds() >= 1000) {
            if (p1_color == 2) {
                Revolver.setPosition(Revolver_launch_p1);
            }
            if (p2_color == 2) {
                Revolver.setPosition(Revolver_launch_p2);
            }
            if (p3_color == 2) {
                Revolver.setPosition(Revolver_launch_p3);
            }
            Ordered_Shooting_Steps_222 = 7;
            Ordered_Shooting_Timer_22.reset();
        }
        if (Ordered_Shooting_Steps_222 == 7 && Ordered_Shooting_Timer_22.milliseconds() >= 800) {
            Loader.setPosition(0.48);
            if (Revolver.getPosition() <= Revolver_launch_p1 + 0.001 && Revolver.getPosition() >= Revolver_launch_p1 - 0.001) {
                p1_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p2 + 0.001 && Revolver.getPosition() >= Revolver_launch_p2 - 0.001) {
                p2_color = 0;
            }
            if (Revolver.getPosition() <= Revolver_launch_p3 + 0.001 && Revolver.getPosition() >= Revolver_launch_p3 - 0.001) {
                p3_color = 0;
            }
            Ordered_Shooting_Steps_222 = 8;
            Ordered_Shooting_Timer_22.reset();
        }
        if (Ordered_Shooting_Steps_222 == 8 && Ordered_Shooting_Timer_22.milliseconds() >= 600) {
            Loader.setPosition(0.77);
            Ordered_Shooting_Steps_222 = 0;
            Ordered_Shooting_Timer_22.reset();
        }
    }
}
*/