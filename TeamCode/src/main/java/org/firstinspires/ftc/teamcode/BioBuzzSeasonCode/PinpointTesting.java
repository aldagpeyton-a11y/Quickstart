package org.firstinspires.ftc.teamcode.BioBuzzSeasonCode;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Pinpoint Testing", group = "Test")
public class PinpointTesting extends OpMode {

    private PinpointLocalizer localizer;

    @Override
    public void init() {
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        localizer.setPose(new Pose(0, 0, 0));
    }

    @Override
    public void loop() {
        localizer.update();
        Pose currentPose = localizer.pose();

        telemetry.addData("X (in)", "%.2f", currentPose.x());
        telemetry.addData("Y (in)", "%.2f", currentPose.y());
        telemetry.addData("Heading (deg)", "%.2f", Math.toDegrees(currentPose.heading()));
        telemetry.update();
    }
}

