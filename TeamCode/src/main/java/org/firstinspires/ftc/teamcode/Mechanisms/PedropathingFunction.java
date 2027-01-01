package org.firstinspires.ftc.teamcode.Mechanisms;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class PedropathingFunction {
    private Follower follower;
    private boolean isAutoDriving = false;
    private Pose currentTarget = null;
    private boolean justArrived = false;

    private final PoseFactory p = PoseFactory.degrees();

    // Example field poses copied from your BlueShooting auto
    public final Pose blueShootLeft  = p.of(80.49856456200679, 9.367326985651484, 90);
    public final Pose blueShootRight  = p.of(85.95000281405808, 133.97560868191354, 270);
    public final Pose redShootLeft = p.of(60.50335731698041, 131.48661413144825, 270);
    public final Pose redShootRight = p.of(55.3746150797935, 7.543121270797912, 90);

    // Stays saved in memory when transitioning from Autonomous to TeleOp!
    public static Pose lastAutoPose = null;

    public PedropathingFunction(HardwareMap hwMap, Pose fallbackStartPose) {
        follower = Constants.create(hwMap);

        if (lastAutoPose != null) {
            follower.setPose(lastAutoPose); // Use exact ending pose from Auto
        } else {
            follower.setPose(fallbackStartPose); // Use fallback if TeleOp started standalone
        }
    }

    // Call this once when a button is pressed to drive from current robot pose to targetPose
    public void driveTo(Pose targetPose) {
        Path dynamicPath = line(follower.pose(), targetPose)
                .linear(follower.pose(), targetPose);
        follower.follow(dynamicPath);
        currentTarget = targetPose;
        isAutoDriving = true;
        justArrived = false;
    }

    // Call this when the driver moves the joysticks so manual control takes back over immediately
    public void cancelAutoDrive() {
        if (isAutoDriving) {
            follower.stop();
            isAutoDriving = false;
            justArrived = false;
            currentTarget = null;
        }
    }

    // Call this every loop() so Pedro Pathing updates odometry and finishes paths cleanly
    public void update() {
        follower.update();
        if (isAutoDriving && !follower.isBusy()) {
            isAutoDriving = false;
            justArrived = true;
        } else {
            justArrived = false;
        }
    }

    public boolean justArrived() {
        return justArrived;
    }

    public Pose getCurrentTarget() {
        return currentTarget;
    }

    public boolean isAutoDriving() {
        return isAutoDriving;
    }

    public Pose getPose() {
        return follower.pose();
    }
}

/*
bellow your follower.update(); in auto add
        PedropathingFunction.lastAutoPose = follower.pose(); //this is a static variable so it keeps is value between auto and teleop
 */

/*
in teleop init add
Pose fallbackStart = PoseFactory.degrees().of(132.68619836395106, 50.51894857895432, 270); // e.g., your park pose
    pedro = new PedropathingFunction(hardwareMap, fallbackStart);
 */

/*
// 1. Declare at top of TeleOp
private PedropathingFunction pedro;
private MecanumDrive drive;

// 2. Inside init()
drive = new MecanumDrive(hardwareMap);
// Pass your expected TeleOp starting pose (or pass your last auto pose if you save it statically!)
pedro = new PedropathingFunction(hardwareMap, pedro.park);

// 3. Inside loop()
pedro.update();

// Press D-Pad Up (or any button you choose) to auto-drive to shootPos2
if (gamepad1.dpadUpWasPressed()) {
    pedro.driveTo(pedro.shootPos2);
}

// Check if the driver is pushing any drive joystick
boolean driverMovingSticks = Math.abs(gamepad1.left_stick_x) > 0.05 ||
                             Math.abs(gamepad1.left_stick_y) > 0.05 ||
                             Math.abs(gamepad1.right_stick_x) > 0.05;

if (driverMovingSticks) {
    // Cancel Pedro Pathing and give driver immediate manual control
    pedro.cancelAutoDrive();
    drive.setDrivePowers(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);
} else if (!pedro.isAutoDriving()) {
    // Hold still when not auto-driving and sticks are released
    drive.stop();
}

telemetry.addData("Auto Driving", pedro.isAutoDriving());
telemetry.addData("Pose (X, Y)", String.format("%.1f, %.1f", pedro.getPose().x(), pedro.getPose().y()));
 */
