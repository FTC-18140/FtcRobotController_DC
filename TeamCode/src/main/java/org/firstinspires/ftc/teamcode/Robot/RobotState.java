package org.firstinspires.ftc.teamcode.Robot;

/** A pose and velocity snapshot from one localization update. */
public final class RobotState {
    public final RobotPose pose;
    public final RobotVelocity velocity;

    public RobotState(RobotPose pose, RobotVelocity velocity) {
        this.pose = pose;
        this.velocity = velocity;
    }
}
