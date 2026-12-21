package org.firstinspires.ftc.teamcode.BeginnerPrograms;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled
@TeleOp
public class GamePad extends OpMode {

    @Override
    public void init() {

    }

    @Override
    public void loop() {
        double speedForward = -gamepad1.left_stick_y / 2.0;
        double speedRightForward = -gamepad1.right_stick_y;
        double diffXJoysticks = gamepad1.left_stick_x - gamepad1.right_stick_x;
        double sumTriggers = gamepad1.right_trigger + gamepad1.left_trigger;

        telemetry.addData("x Left", gamepad1.left_stick_x);
        telemetry.addData("y Left", speedForward);
        telemetry.addData("a button", gamepad1.a);
        telemetry.addData("x Right", gamepad1.right_stick_x);
        telemetry.addData("y Right", speedRightForward);
        telemetry.addData("b button", gamepad1.b);
        telemetry.addData("Difference in x Joysticks", diffXJoysticks);
        telemetry.addData("Sum of Triggers", sumTriggers);

    }
}
