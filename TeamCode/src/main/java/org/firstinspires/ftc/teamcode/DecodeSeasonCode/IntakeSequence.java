package org.firstinspires.ftc.teamcode.DecodeSeasonCode;

import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class IntakeSequence {

    public int p1Color;
    public int p2Color;
    public int p3Color;
    private ColorSensor CS;
    private Servo Revolver;
    private DcMotor Intake;
    private double revolver_intake_p1 = 0.1445;
    private double revolver_intake_p2 = 0.077;
    private double revolver_intake_p3 = 0.007;

    private ElapsedTime intakeTimer = new ElapsedTime();

    private enum IntakeState {
        IDEL,
        REVOLVER_SPIN1,
        REVOLVER_SPIN2,
        REVOLVER_SPIN3,
    }
    private IntakeSequence intakeSequence;
}
