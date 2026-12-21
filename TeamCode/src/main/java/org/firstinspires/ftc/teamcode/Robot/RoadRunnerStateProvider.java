package org.firstinspires.ftc.teamcode.Robot;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import org.firstinspires.ftc.teamcode.Robot.Drives.MecanumDrive;

/** Road Runner localization adapter. Consumers should depend on RobotState instead. */
public final class RoadRunnerStateProvider implements RobotStateProvider {
    private final MecanumDrive drive;
    private RobotState state;

    public RoadRunnerStateProvider(MecanumDrive drive) {
        this.drive = drive;
        state = convert(drive.localizer.getPose(), new PoseVelocity2d(
                new com.acmerobotics.roadrunner.Vector2d(0, 0), 0));
    }

    @Override public RobotState update() {
        PoseVelocity2d velocity = drive.updatePoseEstimate();
        state = convert(drive.localizer.getPose(), velocity);
        return state;
    }

    @Override public RobotState getState() { return state; }

    public void setPose(RobotPose pose) {
        drive.localizer.setPose(new Pose2d(pose.x, pose.y, pose.heading));
        state = new RobotState(pose, state.velocity);
    }

    private static RobotState convert(Pose2d pose, PoseVelocity2d velocity) {
        return new RobotState(
                new RobotPose(pose.position.x, pose.position.y, pose.heading.toDouble()),
                new RobotVelocity(velocity.linearVel.x, velocity.linearVel.y, velocity.angVel));
    }
}
