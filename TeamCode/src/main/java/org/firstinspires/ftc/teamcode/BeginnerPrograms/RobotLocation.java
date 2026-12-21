package org.firstinspires.ftc.teamcode.BeginnerPrograms;

public class RobotLocation {

    double angle;
    double x;

    double y;

public RobotLocation(double angle) {
    this.angle = angle;
}


public double getHeading() {
    //this method normalizes robot heading between -180 and 180
    // Useful for calculating turn angles, especially when crossing the 0,360 boundary

    double angle = this.angle; //copy angle of imu or copy raw angle
    while (angle > 180) {
        angle -= 360; // subtract until in target range
    }
    while (angle <= -180) {
        angle += 360; // add until in target range
    }
return angle; //return normalized value

}

public void turnRobot(double angleChange) {
    angle += angleChange;
}

public void setAngle (double angle) {
    this.angle = angle;
}

public double getAngle() {
    return this.angle;
}

    public void changeX(double changeAmount) {
        x += changeAmount;
    }

    public void setX (double x) {
        this.x = x;
    }

    public double getX() {
        return this.x;
    }

    public void changeY (double changeYAmount) {
    y += changeYAmount;

    }
    public void setY (double y) {
    this.y = y;
    }

    public double getY () {
    return this.y;
    }

}
