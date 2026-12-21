package org.firstinspires.ftc.teamcode.DecodeSeasonCode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class ShootingSequence21 {

public void setP1Color(int color){
    this.p1_color = color;
}
public void setP2Color(int color){
    this.p2_color = color;
}
public void setP3Color(int color){
    this.p3_color = color;
}
public int p1_color;
public int p2_color;
public int p3_color;

public int getP1Color() {
    return p1_color;
}
public int getP2Color(){
    return p2_color;
}
public int getP3color(){
    return p3_color;
}

    private Servo Revolver;
    private Servo Loader;

    private ElapsedTime shootingSequenceTimer = new ElapsedTime();

    private enum ShootingState {
        IDLE,
        REVOLVER_SPIN1,
        LOADER_UP1,
        LOADER_DOWN1,
        REVOLVER_SPIN2,
        LOADER_UP2,
        LOADER_DOWN2,
        REVOLVER_SPIN3,
        LOADER_UP3,
        LOADER_DOWN3,
    }

    private ShootingState shootingState;

    // revolver constants
    private double Revolver_launch_p1 = 0.015;
    private double revolver_launch_p2 = 0.087;
    private double revolver_launch_p3 = 0.1569;
    private double revolver_rotational_time = 1;

    // loader constants
    private double loader_up = 0.48;
    private double loader_down = 0.77;
    private double Loader_up_Timer = 0.6;
    private double Loader_down_Timer = 0.6;

    private int shotsRemaining = 0;


    public void init(HardwareMap hwMap) {
        Revolver = hwMap.get(Servo.class, "Revolver");
        Loader = hwMap.get(Servo.class, "Loader");

        shootingState = ShootingState.IDLE;

        Loader.setPosition(loader_down);
    }

    public void update() {
        switch (shootingState) {
            case IDLE:
                Loader.setPosition(loader_down);
            if(shotsRemaining>0) {
                shootingSequenceTimer.reset();
                shootingState = ShootingState.REVOLVER_SPIN1;
            }
                break;
            case REVOLVER_SPIN1:
                if (p1_color == 1) {
                    Revolver.setPosition(Revolver_launch_p1);
                    p1_color = 0;
                } else if (p2_color == 1) {
                    Revolver.setPosition(revolver_launch_p2);
                    p2_color = 0;
                } else if (p3_color == 1) {
                    Revolver.setPosition(revolver_launch_p3);
                    p3_color = 0;
                }
                Loader.setPosition(loader_down);

                shootingSequenceTimer.reset();
                shootingState = ShootingState.LOADER_UP1;

                break;
            case LOADER_UP1:
                if (shootingSequenceTimer.seconds() > revolver_rotational_time) {
                    Loader.setPosition(loader_up);
                   /* if (Revolver.getPosition() <= Revolver_launch_p1 + 0.005 && Revolver.getPosition() >= Revolver_launch_p1 - 0.005){
                        p1_color = 0;
                    } else if (Revolver.getPosition() <= revolver_launch_p2 + 0.005 && Revolver.getPosition() >= revolver_launch_p2 - 0.005) {
                        p2_color = 0;
                    } else if (Revolver.getPosition() <= revolver_launch_p3 + 0.005 && Revolver.getPosition() >= revolver_launch_p3 - 0.005) {
                        p3_color = 0;
                    }*/

                    shootingSequenceTimer.reset();
                    shootingState = ShootingState.LOADER_DOWN1;
                }
                break;
            case LOADER_DOWN1:
                if (shootingSequenceTimer.seconds() > Loader_up_Timer) {
                    Loader.setPosition(loader_down);

                    shootingSequenceTimer.reset();
                    shootingState = ShootingState.REVOLVER_SPIN2;
                }
                break;
            case REVOLVER_SPIN2:
                if (shootingSequenceTimer.seconds() > Loader_down_Timer) {
                    if (p1_color == 2) {
                        Revolver.setPosition(Revolver_launch_p1);
                        p1_color = 0;
                    } else if (p2_color == 2) {
                        Revolver.setPosition(revolver_launch_p2);
                        p2_color = 0;
                    } else if (p3_color == 2) {
                        Revolver.setPosition(revolver_launch_p3);
                        p3_color = 0;
                    }
                    Loader.setPosition(loader_down);

                    shootingSequenceTimer.reset();
                    shootingState = ShootingState.LOADER_UP2;
                }
                break;
            case LOADER_UP2:
                if (shootingSequenceTimer.seconds() > revolver_rotational_time) {
                    Loader.setPosition(loader_up);
                    /*if (Revolver.getPosition() <= Revolver_launch_p1 + 0.005 && Revolver.getPosition() >= Revolver_launch_p1 - 0.005){
                        p1_color = 0;
                    } else if (Revolver.getPosition() <= revolver_launch_p2 + 0.005 && Revolver.getPosition() >= revolver_launch_p2 - 0.005) {
                        p2_color = 0;
                    } else if (Revolver.getPosition() <= revolver_launch_p3 + 0.005 && Revolver.getPosition() >= revolver_launch_p3 - 0.005) {
                        p3_color = 0;
                    }*/

                    shootingSequenceTimer.reset();
                    shootingState = ShootingState.LOADER_DOWN2;
                }
                break;
            case LOADER_DOWN2:
                if (shootingSequenceTimer.seconds() > Loader_up_Timer) {
                    Loader.setPosition(loader_down);

                    shootingSequenceTimer.reset();
                    shootingState = ShootingState.REVOLVER_SPIN3;
                }
                break;
            case REVOLVER_SPIN3:
                if (shootingSequenceTimer.seconds() > Loader_down_Timer) {
                    if (p1_color == 2) {
                        Revolver.setPosition(Revolver_launch_p1);
                        p1_color = 0;
                    } else if (p2_color == 2) {
                        Revolver.setPosition(revolver_launch_p2);
                        p2_color = 0;
                    } else if (p3_color == 2) {
                        Revolver.setPosition(revolver_launch_p3);
                        p3_color = 0;
                    }
                    Loader.setPosition(loader_down);

                    shootingSequenceTimer.reset();
                    shootingState = ShootingState.LOADER_UP3;
                }
                break;
            case LOADER_UP3:
                if (shootingSequenceTimer.seconds() > revolver_rotational_time) {
                    Loader.setPosition(loader_up);
                   /* if (Revolver.getPosition() <= Revolver_launch_p1 + 0.005 && Revolver.getPosition() >= Revolver_launch_p1 - 0.005){
                        p1_color = 0;
                    } else if (Revolver.getPosition() <= revolver_launch_p2 + 0.005 && Revolver.getPosition() >= revolver_launch_p2 - 0.005) {
                        p2_color = 0;
                    } else if (Revolver.getPosition() <= revolver_launch_p3 + 0.005 && Revolver.getPosition() >= revolver_launch_p3 - 0.005) {
                        p3_color = 0;
                    }*/

                    shootingSequenceTimer.reset();
                    shootingState = ShootingState.LOADER_DOWN3;
                }
                break;
            case LOADER_DOWN3:
                if (shootingSequenceTimer.seconds() > Loader_up_Timer) {
                    Loader.setPosition(loader_down);
                    shotsRemaining = 0;

                    shootingSequenceTimer.reset();
                    shootingState = ShootingState.IDLE;

                }
                break;

        }
    }

    public void fire(int numberOfShots) {
        if (shootingState == ShootingState.IDLE) {
            shotsRemaining = numberOfShots;
        }
    }
    public boolean isBusy(){
        return shootingState != ShootingState.IDLE;
    }
}