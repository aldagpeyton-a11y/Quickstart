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
    private final int MAX_TICKS = 458;
    private final int MIN_TICKS = -458;
    private final double UNWIND_POWER = 0.4;
    private final int UNWIND_TOLERANCE = 15;
    private boolean isUnwinding = false;
    private int unwindTarget = 0;

    private final ElapsedTime timer = new ElapsedTime();

    public void init(HardwareMap hwMap) {
        Turret = hwMap.get(DcMotorEx.class, "Turret");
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
        return Turret.getCurrentPosition();
    }

    public double getLastError () {
        return lastError;
    }

    public void update(LLResult result) {
        double deltaTime = timer.seconds();
        timer.reset();

        int currentTicks = Turret.getCurrentPosition();
        if (!isUnwinding) {
            if (currentTicks >= MAX_TICKS) {
                isUnwinding = true;
                unwindTarget = currentTicks - TICKS_PER_TURRET_360;
            } else if (currentTicks <= MIN_TICKS) {
                isUnwinding = true;
                unwindTarget = currentTicks + TICKS_PER_TURRET_360;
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