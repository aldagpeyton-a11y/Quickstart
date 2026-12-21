package org.firstinspires.ftc.teamcode.BeginnerPrograms;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
@Disabled
@TeleOp
public class IfFunctions extends OpMode {

    @Override
    public void init() {

    }

    @Override
    public void loop() {

        double motorSpeed = -gamepad1.left_stick_y;

        if (!gamepad1.a) {
            telemetry.addData("Motor Speed", motorSpeed * 0.5);
        }

        else if (gamepad1.a) {
            telemetry.addData("Motor Speed", motorSpeed * 1);
        }

        telemetry.addData("Left Stick Y value", motorSpeed);
    }
}
