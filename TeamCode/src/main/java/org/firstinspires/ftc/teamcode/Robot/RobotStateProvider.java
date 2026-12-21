package org.firstinspires.ftc.teamcode.Robot;

/** Source of the robot's current field pose and velocity. */
public interface RobotStateProvider {
    RobotState update();
    RobotState getState();
    void setPose(RobotPose pose);
}
