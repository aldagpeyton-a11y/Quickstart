package org.firstinspires.ftc.teamcode.BeginnerPrograms;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Mechanisms.TestBenchTouchSensorsAndDcMotors;

@Disabled
@TeleOp
public class TouchSensor extends OpMode {

    TestBenchTouchSensorsAndDcMotors bench = new TestBenchTouchSensorsAndDcMotors();

    @Override
    public void init() {
        bench.init(hardwareMap);

    }

    @Override
    public void loop() {
        String touchSensorState = "not pressed";
        if(bench.isTouchSensorPressed()) {
            touchSensorState= "pressed";
        }
        telemetry.addData("Touch Sensor State", bench.isTouchSensorPressed());

    }
}

// A Touch Sensor is a pull up resistor so when you don't push it it is true, otherwise it is false. It is way more acrete for it to be a pull up then a pull down resistor.