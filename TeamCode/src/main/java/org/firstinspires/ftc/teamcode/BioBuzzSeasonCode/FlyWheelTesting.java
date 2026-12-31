package org.firstinspires.ftc.teamcode.BioBuzzSeasonCode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "FlyWheelTesting (Blocks to Java)")
public class FlyWheelTesting extends OpMode {

    private DcMotor Fly_W;

    private double FFGain;
    private int Target_speed;
    private double FFmin;
    private double p_gain;
    private double FeedForward;
    private double FWerror;
    private double Pout;

    @Override
    public void init() {
        Fly_W = hardwareMap.get(DcMotor.class, "Fly_W");
        Fly_W.setDirection(DcMotor.Direction.FORWARD);
        Fly_W.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        FFGain = 0.65;
        Target_speed = 1685;
        FFmin = 0.01;
        p_gain = 0.01;
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) {
            p_gain = p_gain + 0.001;
        }
        if (gamepad1.bWasPressed()) {
            p_gain = p_gain - 0.001;
        }

        FeedForward = FFmin + FFGain;
        FWerror = Target_speed - ((DcMotorEx) Fly_W).getVelocity();
        Pout = FWerror * p_gain;

        Fly_W.setPower(FeedForward + Pout);

        telemetry.addData("Velocity", ((DcMotorEx) Fly_W).getVelocity());
        telemetry.addData("Pgain", p_gain);
        telemetry.update();
    }
}