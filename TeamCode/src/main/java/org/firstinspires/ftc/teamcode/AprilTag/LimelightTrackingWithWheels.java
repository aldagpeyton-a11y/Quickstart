package org.firstinspires.ftc.teamcode.AprilTag;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
@Disabled
public class LimelightTrackingWithWheels extends OpMode {

    private LimelightTagTracker tracker;

    @Override
    public void init() {
        tracker = new LimelightTagTracker();
        tracker.init(hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        tracker.trackTag();
        telemetry.update();
    }
}
