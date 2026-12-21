package org.firstinspires.ftc.teamcode.Robot;

/** Library-independent robot position in field coordinates (inches, radians). */
public final class RobotPose {
    public final double x;
    public final double y;
    public final double heading;

    public RobotPose(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
    }
}
