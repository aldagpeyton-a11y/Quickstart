package org.firstinspires.ftc.teamcode.BioBuzzSeasonCode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "FlyWheelTesting (Blocks to Java)")
public class FlyWheelTesting extends LinearOpMode {

    private DcMotor Fly_W;

    /**
     * This sample contains the bare minimum Blocks for any regular OpMode. The 3 blue
     * Comment Blocks show where to place Initialization code (runs once, after touching the
     * DS INIT button, and before touching the DS Start arrow), Run code (runs once, after
     * touching Start), and Loop code (runs repeatedly while the OpMode is active, namely not
     * Stopped).
     */
    @Override
    public void runOpMode() {
        double FFGain;
        int Target_speed;
        double FFmin;
        double p_gain;
        double FeedForward;
        double FWerror;
        double Pout;

        Fly_W = hardwareMap.get(DcMotor.class, "Fly_W");

        // Put initialization blocks here.
        FFGain = 0.65;
        Target_speed = 1685;
        FFmin = 0.01;
        p_gain = 0.01;
        waitForStart();
        if (opModeIsActive()) {
            // Put run blocks here.
            Fly_W.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            while (opModeIsActive()) {
                if (gamepad1.aWasPressed()) {
                    p_gain = p_gain + 0.001;
                }
                if (gamepad1.bWasPressed()) {
                    p_gain = p_gain - 0.001;
                }
                FeedForward = FFmin + FFGain;
                FWerror = Target_speed - ((DcMotorEx) Fly_W).getVelocity();
                Pout = FWerror * p_gain;
                // Put loop blocks here.
                Fly_W.setDirection(DcMotor.Direction.FORWARD);
                Fly_W.setPower(FeedForward + Pout);
                telemetry.addData("Velocity", ((DcMotorEx) Fly_W).getVelocity());
                telemetry.addData("Pgain", p_gain);
                telemetry.update();
            }
        }
    }
}

