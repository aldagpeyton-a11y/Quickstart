package org.firstinspires.ftc.teamcode.BeginnerPrograms;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Mechanisms.ColorSensorTestBench;

@TeleOp
public class ColorSensor extends OpMode {
    ColorSensorTestBench bench = new ColorSensorTestBench();
    ColorSensorTestBench.DetectedColor detectedColor;

    @Override
    public void init() {

        bench.init(hardwareMap);
    }

    @Override
    public void loop(){
        detectedColor = bench.getDetectedColor(telemetry);
        telemetry.addData("Color Detected", detectedColor);
    }
}
