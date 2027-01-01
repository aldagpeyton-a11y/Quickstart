package org.firstinspires.ftc.teamcode.BioBuzzSeasonCode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

public class TurretFunction {
    private DcMotorEx Turret;

    private double kP = 0.05010;
    private double kD = 0.00700;
    private double goalx = 0;
    private double lastError = 0;
    private double angleTolerage = 2;
    private final double MAX_POWER = 1;
    private double power = 0;

    // Encoder Safety
    private final int TICKS_PER_TURRET_360 = 1000;
    private final int MAX_TICKS = 458; // 90 degrees from 0 point
    private final int MIN_TICKS = -458; // calculated from 28 * motor gear box * gear ratio(if have one)
    private final double UNWIND_POWER = 0.4;
    private final int UNWIND_TOLERANCE = 15;
    private boolean isUnwinding = false;
    private int unwindTarget = 0;
    public static int lastAutoTicks = 0;
    private int tickOffset = 0;

    private final ElapsedTime timer = new ElapsedTime();

    public void init(HardwareMap hwMap) {
        Turret = hwMap.get(DcMotorEx.class, "Turret");
        tickOffset = lastAutoTicks; // Inherit ending ticks from Auto (0 if TeleOp started standalone)
        Turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void setkP(double newKP) {
        kP = newKP;
    }

    public double getkP() {
        return kP;
    }

    public void setkD(double newKD) {
        kD = newKD;
    }

    public double getkD() {
        return kD;
    }

    public void resetTimer() {
        timer.reset();
    }

    public int getTurretTicks() {
        return Turret.getCurrentPosition() + tickOffset;
    }

    //Holds teh turret at 0 ticks during Autonomous without needing the limelight
    public void holdZero() {
        int currentTicks = getTurretTicks();
        lastAutoTicks = currentTicks; // Keep static variable updated for TeleOp

        int error = 0 - currentTicks;

        if (Math.abs(error) <= UNWIND_TOLERANCE) {
            Turret.setPower(0);
        } else {
            // Proportional hold back to 0 ticks, capped at UNWIND_POWER (0.4)
            double holdPower = Range.clip(error * 0.005, -UNWIND_POWER, UNWIND_POWER);
            Turret.setPower(holdPower);
        }
    }

    public double getLastError () {
        return lastError;
    }

    public void update(LLResult result) {
        double deltaTime = timer.seconds();
        timer.reset();

        int currentTicks = getTurretTicks();
        lastAutoTicks = currentTicks; // Keep static variable updated for TeleOp

        if (!isUnwinding) {
            if (currentTicks >= MAX_TICKS || currentTicks <= MIN_TICKS) {
                isUnwinding = true;
                unwindTarget = 0; // Safely return to center (0 ticks) instead of overshooting MIN_TICKS
            }
        }

        if (isUnwinding) {
            int tickError = unwindTarget - currentTicks;

            if (Math.abs(tickError) <= UNWIND_TOLERANCE) {
                Turret.setPower(0);
                isUnwinding = false;
                lastError = 0;
            } else {
                double unwindPower = (tickError > 0) ? UNWIND_POWER : -UNWIND_POWER;
                Turret.setPower(unwindPower);
            }
            return;
        }

        if (result == null || !result.isValid()) {
            Turret.setPower(0);
            lastError = 0;
            return;
        }

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) {
            Turret.setPower(0);
            lastError = 0;
            return;
        }

        // Start PD controller
        LLResultTypes.FiducialResult tag30 = null;
        LLResultTypes.FiducialResult tag31 = null;
        LLResultTypes.FiducialResult tag32 = null;
        LLResultTypes.FiducialResult tag33 = null;

        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            int id = fiducial.getFiducialId();
            if (id == 30) tag30 = fiducial;
            else if (id == 31) tag31 = fiducial;
            else if (id == 32) tag32 = fiducial;
            else if (id == 33) tag33 = fiducial;
        }

        if (tag30 == null || tag31 == null || tag32 == null || tag33 == null) {
            Turret.setPower(0);
            lastError = 0;
            return;
        }

        double avgBearing = (tag30.getTargetXDegrees() +
                tag31.getTargetXDegrees() +
                tag32.getTargetXDegrees() +
                tag33.getTargetXDegrees()) / 4.0;

        double error = goalx - avgBearing;
        double pTerm = error * kP;

        double dTerm = 0;
        if (deltaTime > 0) {
            dTerm = ((error - lastError) / deltaTime) * kD;
        }

        if (Math.abs(error) < angleTolerage) {
            power = 0;
        } else {
            power = Range.clip(pTerm + dTerm, -MAX_POWER, MAX_POWER);
        }

        Turret.setPower(power);
        lastError = error;
    }
}

/*
After extends OpMode add
 private Limelight3A limelight3A;
    private TurretFunction turret = new TurretFunction();
 */

/*
In init add
limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.pipelineSwitch(0); // Change 0 to the pipeline slot with your AprilTag pipeline

        turret.init(hardwareMap);
 */

/*
In loop add
LLResult result = limelight3A.getLatestResult();
        turret.update(result);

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
        telemetry.addData("Turret Ticks", turret.getTurretTicks());
        telemetry.addData("Last Error (deg)", "%.2f", turret.getLastError());
 */

/*
Only in autos add this
@Override
    public void init() {
        TurretFunction.lastAutoTicks = 0; // Fresh 0 at the start of Auto
        turret.init(hardwareMap);
        // ... rest of your auto init
    }
 */

/*
To just make the turret stay and hold at 0 ticks throughout the auto add
private TurretFuncion turret = new TurretFunction(); bellow extends opmode

Inide init add
TurretFunction.lastAutoTicks = 0;
turret.init(hardwareMap);

Inside loop add
turret.holdZero();

 */

/*
To make a teleop just hold the turret at 0 add
// 1. At the top of your TeleOp class (replaces `private DcMotor Turret;`)
private TurretFunction turret = new TurretFunction();

// 2. Inside init() (replaces `Turret = hardwareMap.get(DcMotor.class, "Turret");`)
turret.init(hardwareMap);

// 3. Inside loop() (runs every cycle to return to 0 and hold it there)
turret.holdZero();

// 4. Optional telemetry inside loop()
telemetry.addData("Turret Ticks", turret.getTurretTicks());
 */