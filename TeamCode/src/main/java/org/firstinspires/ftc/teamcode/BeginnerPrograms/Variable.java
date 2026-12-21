package org.firstinspires.ftc.teamcode.BeginnerPrograms;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
@Disabled
@TeleOp
public class Variable extends OpMode {

    @Override
    public void init() {
int teamNumber = 26842;
double motorSpeed = 0.75;
boolean clawClosed = true;
String teamName = "Nucor Silver";
int motorAngle = 170;

telemetry.addData("Team Number", teamNumber);
telemetry.addData("Motor Speed", motorSpeed);
telemetry.addData("Claw Closed", clawClosed);
telemetry.addData("Name", teamName);
telemetry.addData("Motor Angle", motorAngle);

    }

    @Override
    public void loop() {

    }
}
