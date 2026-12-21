package org.firstinspires.ftc.teamcode.Mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class TestBenchTouchSensorsAndDcMotors {

    private DigitalChannel touchSensor;
    private DcMotor motor;
    private double ticksPerRev;

    public void init(HardwareMap hwMap) {
        //touch sensor code
        touchSensor = hwMap.get(DigitalChannel.class, "touch_sensor");
        touchSensor.setMode(DigitalChannel.Mode.INPUT);

        //DC motor code
        motor = hwMap.get(DcMotor.class,"motor");//point to put the name of the name of the motor in configuration here in green motor
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        ticksPerRev = motor.getMotorType().getTicksPerRev();
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    // touch sensor code
    public boolean isTouchSensorPressed() {

        return !touchSensor.getState();
    }

    public boolean isTouchSensorReleased () {

        return touchSensor.getState();
    }

//motor code
public void setMotorSpeed(double speed) {
    //acceptts vallues from -1.0 to 1.0
    motor.setPower(speed);
}
    public double getMotorRevs () {
        return motor.getCurrentPosition() / ticksPerRev; // normalizing ticks to revolutions, if have a gear ratio you also say 2:1 then multiply it by 2
    }

    public void setMotorZeroBehavior(DcMotor.ZeroPowerBehavior zeroBehavior) {
        motor.setZeroPowerBehavior(zeroBehavior);
    }

}
