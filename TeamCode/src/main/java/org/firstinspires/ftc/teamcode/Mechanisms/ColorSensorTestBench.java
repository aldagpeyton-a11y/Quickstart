package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.Telemetry;


public class ColorSensorTestBench {

    NormalizedColorSensor colorSensor;

    public enum DetectedColor {
        GREEN,
        PURPLE,
        UNKOWN
    }

    public void init(HardwareMap hwMap) {
        colorSensor = hwMap.get(NormalizedColorSensor.class, "CS");
        colorSensor.setGain(9);
    }

    public DetectedColor getDetectedColor(Telemetry telemetry) {
        NormalizedRGBA colors = colorSensor.getNormalizedColors();

        float normRed, normGreen, normBlue;
        normRed = colors.red / colors.alpha;
        normGreen = colors.green / colors.alpha;
        normBlue = colors.blue / colors.alpha;

        telemetry.addData("Red", normRed);
        telemetry.addData("Green", normGreen);
        telemetry.addData("Blue", normBlue);

        /*
        green, purple
        GREEN = >0.04, >0.11, <0.09
        PURPLE = <0.06, <0.08, <0.1
         */

        if (normRed > 0.04 && normGreen > 0.11 && normBlue <0.09 || normRed > 0.05 && normGreen > 0.1 && normBlue > 0.95){
            return DetectedColor.GREEN;
        } else if (normRed < 0.07 && normGreen < 0.08 && normBlue < 0.1 || normRed > 0.06 && normGreen > 0.08 && normBlue > 0.95) {
                return DetectedColor.PURPLE;
            }
        else {
            return DetectedColor.UNKOWN;
        }

    }
}


