package org.firstinspires.ftc.teamcode.Robot;

/** Library-independent velocity in inches/second and radians/second.
 * Providers must preserve the linear velocity frame expected by the consumers.
 */
public final class RobotVelocity {
    public final double vx;
    public final double vy;
    public final double angular;

    public RobotVelocity(double vx, double vy, double angular) {
        this.vx = vx;
        this.vy = vy;
        this.angular = angular;
    }
}
