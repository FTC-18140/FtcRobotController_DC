package org.firstinspires.ftc.teamcode.Robot;

import static org.firstinspires.ftc.teamcode.TelemetryConfig.DEBUG_TURRET;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Utilities.BufferedDataLoggable;
import org.firstinspires.ftc.teamcode.Utilities.BufferedDataLogger;
import org.firstinspires.ftc.teamcode.Utilities.LoopTime;

@Config
public class TurretAimSolver implements BufferedDataLoggable
{
    Telemetry telemetry = null;

    private Vector2 targetPos = null;
    private static final Vector2 targetPosBlue = new Vector2(67.0, 67.0);
    private static final Vector2 targetPosRed = new Vector2(67.0, -67.0);
    private RobotPose lastOdoPose = null; // Used to calculate delta
    private RobotPose currentOdoPose = null;
    private RobotVelocity currentOdoVelocity = new RobotVelocity(0, 0, 0);
    public static double TURRET_OFFSET_X = -0.94488;
    public static double TURRET_OFFSET_Y = -3.04528;
    private double currentTurretAngle = 0.0;
    private AimSolution solution = null;
    private Vector2 trueTargetVector = null;
    private double distance = 0.0;
    public static double LOOKAHEAD = 0.15;
    private BufferedDataLogger.Field robotXLog;
    private BufferedDataLogger.Field robotYLog;
    private BufferedDataLogger.Field robotHeadingLog;
    private BufferedDataLogger.Field robotVxLog;
    private BufferedDataLogger.Field robotVyLog;
    private BufferedDataLogger.Field robotOmegaLog;
    private BufferedDataLogger.Field targetVectorXLog;
    private BufferedDataLogger.Field targetVectorYLog;
    private BufferedDataLogger.Field distanceLog;
    private BufferedDataLogger.Field currentTurretAngleLog;
    private BufferedDataLogger.Field lookaheadLog;


    public void init(HardwareMap hwMap, Telemetry telem, RobotPose startPose)
    {
        telemetry = telem;

        lastOdoPose = startPose;
        targetPos = targetPosBlue;
        currentOdoPose = startPose;
        getAutoAimAngle();  // used to initialize trueTargetVector
    }

    @Override
    public void registerLogFields(BufferedDataLogger logger)
    {
        robotXLog = logger.registerField("aim_robot_x_in");
        robotYLog = logger.registerField("aim_robot_y_in");
        robotHeadingLog = logger.registerField("aim_robot_heading_rad");
        robotVxLog = logger.registerField("aim_robot_vx_in_s");
        robotVyLog = logger.registerField("aim_robot_vy_in_s");
        robotOmegaLog = logger.registerField("aim_robot_omega_rad_s");
        targetVectorXLog = logger.registerField("aim_target_vector_x_in");
        targetVectorYLog = logger.registerField("aim_target_vector_y_in");
        distanceLog = logger.registerField("aim_distance_in");
        currentTurretAngleLog = logger.registerField("aim_current_turret_angle_deg");
        lookaheadLog = logger.registerField("aim_lookahead_s");
    }

    @Override
    public void logData(BufferedDataLogger logger)
    {
        logger.set(robotXLog, currentOdoPose.x);
        logger.set(robotYLog, currentOdoPose.y);
        logger.set(robotHeadingLog, currentOdoPose.heading);
        logger.set(robotVxLog, currentOdoVelocity.vx);
        logger.set(robotVyLog, currentOdoVelocity.vy);
        logger.set(robotOmegaLog, currentOdoVelocity.angular);
        logger.set(targetVectorXLog, trueTargetVector == null ? Double.NaN : trueTargetVector.x);
        logger.set(targetVectorYLog, trueTargetVector == null ? Double.NaN : trueTargetVector.y);
        logger.set(distanceLog, distance);
        logger.set(currentTurretAngleLog, currentTurretAngle);
        logger.set(lookaheadLog, LOOKAHEAD);
    }

    public void setAlliance(ThunderBot2025.Alliance_Color color2025)
    {
        if (color2025 == ThunderBot2025.Alliance_Color.RED)
        {
            targetPos = targetPosRed;
        }
        else if (color2025 == ThunderBot2025.Alliance_Color.BLUE)
        {
            targetPos = targetPosBlue;
        }
    }

    public void update(RobotPose currentOdoPose, RobotVelocity currentOdoVelocity, double currentTurretAngle)
    {
        this.currentOdoPose = currentOdoPose;
        this.currentTurretAngle = currentTurretAngle;
        this.currentOdoVelocity = currentOdoVelocity;
        double dt = LoopTime.LOOP_TIME;

        // Handle first loop where lastOdoPose is not yet initialized
        if (null == lastOdoPose)
        {
            lastOdoPose = currentOdoPose;
            // Early exit if this is the very first update and there's no prior pose to calculate delta
            return;
        }

        double currentDesiredAngle = getAutoAimAngle();  // what do I need to aim at now ?

        RobotPose futurePose = getFuturePosition(LOOKAHEAD); // where will I be located in the future ?
        double futureDesiredAngle = getAutoAimAngle(futurePose); // what will I need to aim at from this future position ?
        double desiredAngularVelocity = (futureDesiredAngle - currentDesiredAngle ) / LOOKAHEAD; // how much is my desired aim drifting over time ?
        solution = new AimSolution( currentDesiredAngle, desiredAngularVelocity, distance);

        if (DEBUG_TURRET)
        {
            telemetry.addData("AimSolution Angle", currentDesiredAngle);
        }
    }

    public AimSolution getSolution()
    {
        return solution;
    }

    private double getAutoAimAngle()
    {
        return getAutoAimAngle(currentOdoPose);
    }

    private double getAutoAimAngle( RobotPose thePose )
    {
        double targetTurretAngle;

        // Ensure targetPos is set (e.g., by setAlliance) before calculating.
        // If targetPos is null, we can't calculate a target.
        if (targetPos != null)
        {
            // Vector from Turret offset pos to Goal
            trueTargetVector = targetPos.minus(new Vector2(thePose.x, thePose.y).plus(getTurretOffsetPosInRobotSpace()));
            distance = trueTargetVector.norm();


            // Calculate the absolute field-centric angle to the goal (Radians)
            double fieldAngleToGoal = Math.atan2(trueTargetVector.y, trueTargetVector.x);

            // HANDLE IMU WRAPPING:
            // We turn the raw angle into a Rotation2d and subtract our robot heading.
            // This yields the shortest relative distance from robot-front to goal,
            // automatically handling the jump across the +/- 180 degree line.
            double relativeAngleRad = Math.atan2(Math.sin(fieldAngleToGoal - thePose.heading), Math.cos(fieldAngleToGoal - thePose.heading));

            // Convert result to Degrees for the Turret Subsystem. Negative because turret rotation is reversed.
            targetTurretAngle = -Math.toDegrees(relativeAngleRad);

            // --- NORMALIZATION LOGIC ---
            // Adjust the calculated target angle to be within the continuous range of the turret
            // and closest to its current position, to avoid unnecessary 360-degree rotations.

//            while (180.0 < targetTurretAngle - currentTurretAngle)
//            {
//                targetTurretAngle -= 360.0;
//            }
//            while (-180.0 >= targetTurretAngle - currentTurretAngle)
//            {
//                targetTurretAngle += 360.0;
//            }
        }
        else
        {
            // If no pose or target is available, effectively hold current position.
            telemetry.addData("Aiming Mode", "IDLE (No Target Found)");
            return currentTurretAngle;
        }
        return targetTurretAngle;
    }

    private RobotPose getFuturePosition( double lookahead ) {
        // 1. Define lookahead time (seconds)
        double dt = lookahead;
//        .LOOP_TIME; // Adjust this based on how far ahead you want to predict

        // 2. Predict future position
        // Linear: pos + (velocity * dt)
        // Heading: heading + (angVel * dt)
        Vector2 futurePos = new Vector2(currentOdoPose.x, currentOdoPose.y).plus(new Vector2(currentOdoVelocity.vx, currentOdoVelocity.vy).times(dt));
        double futureHeading = currentOdoPose.heading + currentOdoVelocity.angular * dt;

        return new RobotPose(futurePos.x, futurePos.y, futureHeading);
    }

    // Then, update your logic that calls this (likely in your update loop)


    private Vector2 getTurretOffsetPosInRobotSpace()
    {
        double robotHeading = currentOdoPose.heading;
        return new Vector2(
                TURRET_OFFSET_Y * Math.sin(-robotHeading) + (TURRET_OFFSET_X) * Math.cos(-robotHeading),
                TURRET_OFFSET_Y * Math.cos(-robotHeading) - (TURRET_OFFSET_X) * Math.sin(-robotHeading)
        );
    }

    public void moveTargetForTesting(double degrees)
    {
        if (targetPos != null)
        {
            double rads = Math.toRadians(degrees);
            double cos = Math.cos(rads);
            double sin = Math.sin(rads);

            targetPos = new Vector2(
                    targetPos.x * cos - targetPos.y * sin,
                    targetPos.x * sin + targetPos.y * cos
            );
        }
    }


}
