package org.firstinspires.ftc.teamcode.BeginnerPrograms;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Mechanisms.TestBenchDistanceSensor;

@Disabled
@TeleOp
public class DistanceSensorBeginner extends OpMode {
    TestBenchDistanceSensor bench = new TestBenchDistanceSensor();
    double distance;

    @Override
    public void init() {
        bench.init(hardwareMap);

    }

    @Override
    public void loop() {
        distance = bench.getDistance();

        if (distance <= 10) {
            telemetry.addData("Object", "Too Close!");
        }
        else {
            telemetry.addData("Object", "Far Enough Away");
        }
        telemetry.addData("Distance", bench.getDistance());

    }
}
