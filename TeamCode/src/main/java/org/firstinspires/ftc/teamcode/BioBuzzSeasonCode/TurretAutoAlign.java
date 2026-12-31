package org.firstinspires.ftc.teamcode.BioBuzzSeasonCode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Mechanisms.MecanumDrive;

@TeleOp(name = "TurretAutoAlign")
public class TurretAutoAlign extends OpMode {
    private MecanumDrive drive;
    private Limelight3A limelight3A;
    private TurretFunction turret = new TurretFunction();

    // Used to auto update P and D
    double[] stepSizes = {0.1, 0.01, 0.001, 0.0001, 0.00001};
    // Index to select the current step size from the array
    int stepIndex = 2;

    @Override
    public void init() {
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.pipelineSwitch(0); // Change 0 to the pipeline slot with your AprilTag pipeline

        turret.init(hardwareMap);

        drive = new MecanumDrive(hardwareMap);

        telemetry.addLine("Initialized all mechanisms");
    }

    @Override
    public void start() {
        limelight3A.start();
        turret.resetTimer();
    }

    @Override
    public void loop() {
        drive.setDrivePowers(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);
        // 1. Grab the latest frame from Limelight 3A and pass it to TurretFunction once
        LLResult result = limelight3A.getLatestResult();
        turret.update(result);

        // 2. Update P and D on the fly
        // 'B' button cycles through the different step sizes for tuning precision
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        // D-pad left/right adjusts the P gain
        if (gamepad1.dpadLeftWasPressed()) {
            turret.setkP(turret.getkP() - stepSizes[stepIndex]);
        }
        if (gamepad1.dpadRightWasPressed()) {
            turret.setkP(turret.getkP() + stepSizes[stepIndex]);
        }

        // D-pad up/down adjusts the D gain
        if (gamepad1.dpadDownWasPressed()) {
            turret.setkD(turret.getkD() - stepSizes[stepIndex]);
        }
        if (gamepad1.dpadUpWasPressed()) {
            turret.setkD(turret.getkD() + stepSizes[stepIndex]);
        }

        // 3. Check if all 4 tags (30, 31, 32, 33) are visible for telemetry display
        boolean saw30 = false, saw31 = false, saw32 = false, saw33 = false;
        if (result != null && result.isValid() && result.getFiducialResults() != null) {
            for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
                int id = fiducial.getFiducialId();
                if (id == 30) saw30 = true;
                else if (id == 31) saw31 = true;
                else if (id == 32) saw32 = true;
                else if (id == 33) saw33 = true;
            }
        }

        if (saw30 && saw31 && saw32 && saw33) {
            telemetry.addLine("All 4 Tags Detected (30, 31, 32, 33)");
        } else {
            telemetry.addData("Tags Seen", "30:%b 31:%b 32:%b 33:%b", saw30, saw31, saw32, saw33);
        }

        telemetry.addLine("---------------------------");
        telemetry.addData("Turret Ticks", turret.getTurretTicks());
        telemetry.addData("Tuning P", "%.5f (D-Pad L/R)", turret.getkP());
        telemetry.addData("Tuning D", "%.5f (D-Pad U/D)", turret.getkD());
        telemetry.addData("Step Size", "%.5f (B Button)", stepSizes[stepIndex]);
        telemetry.addData("Last Error (deg)", "%.2f", turret.getLastError());
        telemetry.update();
    }

    @Override
    public void stop() {
        limelight3A.stop();
    }
}
