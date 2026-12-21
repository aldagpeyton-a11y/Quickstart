package org.firstinspires.ftc.teamcode.BeginnerPrograms;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Mechanisms.TestBenchTouchSensorsAndDcMotors;

@Disabled
@TeleOp
public class DcMotorBeginner extends OpMode {
    TestBenchTouchSensorsAndDcMotors bench = new TestBenchTouchSensorsAndDcMotors();

    @Override
    public void init() {
        bench.init(hardwareMap);

    }

    @Override
    public void loop() {
        //runs when touch sensor is pressed
        double motorSpeed = gamepad1.left_stick_y;

        bench.setMotorSpeed(motorSpeed); //Without any if statements you can just use this one and the one above it to just use the joystick


        if (gamepad1.a) {
            bench.setMotorZeroBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        else if (gamepad1.b) {
            bench.setMotorZeroBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        telemetry.addData("Motor Revs", bench.getMotorRevs());

    }
}
/*
if (bench.isTouchSensorPressed()) {
            bench.setMotorSpeed(0.5);
        }
        else {
            bench.setMotorSpeed(0.0);
        }
Make motor move with touch sensor
 */