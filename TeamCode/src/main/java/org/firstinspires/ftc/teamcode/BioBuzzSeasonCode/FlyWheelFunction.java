package org.firstinspires.ftc.teamcode.BioBuzzSeasonCode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class FlyWheelFunction {

    private DcMotorEx flyWheel;

    // Tuned constants from your test code
    private double ffGain = 0.65;
    private double ffMin = 0.01;
    private double pGain = 0.01;
    private int defaultTargetSpeed = 1685;

    // Constructor: sets up the motor during init
    public FlyWheelFunction(HardwareMap hardwareMap) {
        flyWheel = hardwareMap.get(DcMotorEx.class, "Fly_W");
        flyWheel.setDirection(DcMotor.Direction.FORWARD);
        flyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // Call this repeatedly inside your loop using your default speed (1685)
    public void run() {
        run(defaultTargetSpeed);
    }

    // Overloaded method in case you want a custom speed in one of your 4 OpModes
    public void run(double targetSpeed) {
        double feedForward = ffMin + ffGain;
        double fwError = targetSpeed - flyWheel.getVelocity();
        double pOut = fwError * pGain;

        flyWheel.setPower(feedForward + pOut);
    }

    // Call this when you want the flywheel to stop
    public void stop() {
        flyWheel.setPower(0);
    }

    // Helper if you still want to display velocity in telemetry
    public double getVelocity() {
        return flyWheel.getVelocity();
    }
}

/*
add this below your extends OpMode
private FlyWheelFunction flywheel;
private int FlyW_On = 0;
 */

/*
inside your init add
flywheel = new FlyWheelFunction(hardwareMap);
 */

/*
inside your loop add
if (gamepad1.bWasPressed()) {
    if (FlyW_On == 0) {
        FlyW_On = 1;
    } else {
        FlyW_On = 0;
    }
}

if (FlyW_On == 1) {
    flywheel.run();
} else {
    flywheel.stop();
}

telemetry.addData("Flywheel Velocity", flywheel.getVelocity());
telemetry.addData("Flywheel On", FlyW_On == 1);
 */