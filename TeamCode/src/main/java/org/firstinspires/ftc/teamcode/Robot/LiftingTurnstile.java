package org.firstinspires.ftc.teamcode.Robot;
import static com.qualcomm.robotcore.eventloop.opmode.OpMode.blackboard;
import static org.firstinspires.ftc.teamcode.Robot.Turnstile.STARTING_ANGLE_KEY;
import static org.firstinspires.ftc.teamcode.TelemetryConfig.DEBUG_LIFTING_TURNSTILE;
import static org.firstinspires.ftc.teamcode.TelemetryConfig.SHOW_DEBUG_ALL;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot.Drives.MecanumDrive;
import org.firstinspires.ftc.teamcode.Utilities.LoopTime;
import org.firstinspires.ftc.teamcode.Utilities.BufferedDataLoggable;
import org.firstinspires.ftc.teamcode.Utilities.BufferedDataLogger;
import org.firstinspires.ftc.teamcode.Utilities.PIDController;

@Config
public class LiftingTurnstile implements BufferedDataLoggable
{
    // --- Hardware & Utilities ---
    private CRServo indexerServo1;
    private CRServo indexerServo2;
    private DcMotorEx indexMotor;
    private TouchSensor limitSwitch;
    private PIDController angleController;
    private double currentAngle = 0;
    private double startingAngle = 0;
    private double targetAngle = 0;
    private boolean limitSwitchPressed = false;
    private boolean firstLSPressed = false;
    private boolean isHomed = false;
    private Telemetry telemetry;

    public static double P = 0.0027, I = 0.0, D = 0.00011;
    public static double LAUNCH_D = 0.00015;
    public static double LAUNCH_P = 0.0037;
    private State currentState = State.OFF;

    private static final double COUNTS_PER_REVOLUTION = 8192;
    private static final double COUNTS_PER_DEGREE = COUNTS_PER_REVOLUTION / 360;

    private enum State {OFF, HOMING, CONTROL_TO_ANGLE, SPAM_LAUNCH, SEQUENTIAL_LAUNCH} // Added MANUAL_SPIN

    public static double LAUNCHING_POWER = 0.3;
    public static double CONTROLLING_POWER = 0.6
            ;
    public static double HOMING_POWER = 0.075;
    public static double ANGLE_TOLERANCE = 7.5;// In degrees
    public static double BACKWARD_TOLERANCE = 30;
    public static double LAUNCH_DECEL_ANGLE = 45;

    public static double INITIAL_CONTROL_POWER = 0.05;
    public static double POWER_RAMP_TIME_CONSTANT = 0.125;
    public static double MULTI_SHOT_DELAY = 0.175;

    private double currentControlLimit = INITIAL_CONTROL_POWER;
    ElapsedTime moveTimer = new ElapsedTime();
    private int launchesRemaining = 0;
    private ElapsedTime launchPauseTimer = new ElapsedTime();
    private boolean waitingForPause = false;
    private double lastAppliedPower = 0.0;
    private double lastPidPower = 0.0;
    private BufferedDataLogger.Field stateLog;
    private BufferedDataLogger.Field angleLog;
    private BufferedDataLogger.Field targetAngleLog;
    private BufferedDataLogger.Field angleErrorLog;
    private BufferedDataLogger.Field controlLimitLog;
    private BufferedDataLogger.Field appliedPowerLog;
    private BufferedDataLogger.Field pidPowerLog;
    private BufferedDataLogger.Field limitSwitchLog;
    private BufferedDataLogger.Field homedLog;
    private BufferedDataLogger.Field launchesRemainingLog;
    private BufferedDataLogger.Field waitingForPauseLog;

    public static double MINIMUM_PWR = 0.0;

    public void init(HardwareMap hwMap, Telemetry telem)
    {
        telemetry = telem;
        angleController = new PIDController(P, I, D);

        try
        {
            indexerServo1 = hwMap.crservo.get("indexer");
            indexerServo2 = hwMap.crservo.get("indexer2");

            indexMotor = hwMap.get(DcMotorEx.class, MecanumDrive.LEFT_FRONT_MOTOR);
            limitSwitch = hwMap.get(TouchSensor.class, "indexerLimit");

            indexMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); // Use our own P
            indexMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // Use our own PID
        }
        catch (RuntimeException e)
        {
            telemetry.addData("Turnstile Hardware Not Found", e.getMessage());
        }
        startingAngle = (double) blackboard.getOrDefault(STARTING_ANGLE_KEY, (double) 0);
    }

    @Override
    public void registerLogFields(BufferedDataLogger logger)
    {
        stateLog = logger.registerField("turnstile_state");
        angleLog = logger.registerField("turnstile_angle_deg");
        targetAngleLog = logger.registerField("turnstile_target_angle_deg");
        angleErrorLog = logger.registerField("turnstile_error_deg");
        controlLimitLog = logger.registerField("turnstile_control_limit");
        appliedPowerLog = logger.registerField("turnstile_applied_power");
        pidPowerLog = logger.registerField("turnstile_pid_power");
        limitSwitchLog = logger.registerField("turnstile_limit_switch");
        homedLog = logger.registerField("turnstile_homed");
        launchesRemainingLog = logger.registerField("turnstile_launches_remaining");
        waitingForPauseLog = logger.registerField("turnstile_waiting_for_pause");
    }

    @Override
    public void logData(BufferedDataLogger logger)
    {
        logger.set(stateLog, currentState.ordinal());
        logger.set(angleLog, currentAngle);
        logger.set(targetAngleLog, targetAngle);
        logger.set(angleErrorLog, targetAngle - currentAngle);
        logger.set(controlLimitLog, currentControlLimit);
        logger.set(appliedPowerLog, lastAppliedPower);
        logger.set(pidPowerLog, lastPidPower);
        logger.set(limitSwitchLog, limitSwitchPressed ? 1.0 : 0.0);
        logger.set(homedLog, isHomed ? 1.0 : 0.0);
        logger.set(launchesRemainingLog, launchesRemaining);
        logger.set(waitingForPauseLog, waitingForPause ? 1.0 : 0.0);
    }

    public void seekToAngle(double targetAngle)
    {
        targetAngle = ((targetAngle % 360) + 360) % 360; // Make sure angle is within [0, 360]
//        telemetry.addData("Go To This Angle", targetAngle);

        // Shortest path error in [-180,180]
        double error = targetAngle - (currentAngle % 360.0);
        error = ((error + 180) % 360) - 180;

//        telemetry.addData("My Current Angle", currentAngle);
        // If error is too far behind, force forward rotation
        if (error < -ANGLE_TOLERANCE && Math.abs(error) > BACKWARD_TOLERANCE)
        {
            error += 360.0;
        }
//        telemetry.addData("The error -- how much I am off", error);
        this.targetAngle = currentAngle + error;
//        telemetry.addData("My NEW Targer Angle", this.targetAngle);
        currentControlLimit = INITIAL_CONTROL_POWER;
        currentState = State.CONTROL_TO_ANGLE;
        moveTimer.reset();
    }

    public void home()
    {
        isHomed = false;
        currentState = State.HOMING;
    }

    private void launchSlots(int numToLaunch)
    {
        // If numToLaunch is 3, this becomes -(120 * 4) = -480 degrees
        double moveAmount = -(120.0 * numToLaunch);
        targetAngle = currentAngle + moveAmount;
//        currentState = State.LAUNCHING;
        if ( numToLaunch < 3 )
        {
            angleController.setPID(P, I, D);
            currentState = State.CONTROL_TO_ANGLE;
        }
        else
        {
            angleController.setPID(LAUNCH_P, I, LAUNCH_D);
            currentState = State.SPAM_LAUNCH;
        }
    }

    public void launchAll()
    {
        launchSlots(4);
    }

    public void launchAllSequential()
    {
        launchesRemaining = 4;
        waitingForPause = false;

        currentState = State.SEQUENTIAL_LAUNCH;
        angleController.setPID(LAUNCH_P, I, LAUNCH_D);
        startNextLaunch();
    }

    private void startNextLaunch()
    {
        targetAngle = currentAngle - 120;
        launchesRemaining--;

        currentControlLimit = INITIAL_CONTROL_POWER;
        moveTimer.reset();
    }

    public void launchOne()
    {
        launchSlots(1);
    }


    public double getAngleError()
    {
        return Math.abs(targetAngle - currentAngle);
    }
    public boolean isAtTarget()
    {
        return (Math.abs(currentAngle - targetAngle ) < ANGLE_TOLERANCE);
    }

    public boolean isHomed()
    {
        return isHomed;
    }
    public void update()
    {
        // 1. Hardware Read (Keep it at the top)
        currentAngle = indexMotor.getCurrentPosition() / COUNTS_PER_DEGREE + startingAngle;
        limitSwitchPressed = limitSwitch.isPressed();
        double pwr = 0;
        double pidPwr = 0;

        double elapsedMoveTime = moveTimer.seconds();
        double alpha = 1.0-Math.exp(-elapsedMoveTime/POWER_RAMP_TIME_CONSTANT);
        double targetPower = CONTROLLING_POWER;

        if ( currentState == State.SPAM_LAUNCH )
        {
            targetPower = LAUNCHING_POWER;
        }

        // Ramp the control power limit up to CONTROLLING_POWER
        currentControlLimit = INITIAL_CONTROL_POWER + alpha*(targetPower - INITIAL_CONTROL_POWER);

        currentControlLimit = Math.min(currentControlLimit, targetPower);

        // 2. State Machine
        switch (currentState)
        {
            case OFF:
                pwr = 0;
                stopServos();
                break;
            case HOMING:
                if (limitSwitchPressed && !firstLSPressed )
                {
                    pwr = -0.06;
                    firstLSPressed = true;
                }
                else if (!limitSwitchPressed && firstLSPressed)
                {
                    pwr = -0.06;
                }
                else if (limitSwitchPressed )
                {
                    finalizeHome();
                    currentState = State.CONTROL_TO_ANGLE;
                    firstLSPressed = false;
                }
                else
                {
                    pwr = HOMING_POWER;
                }

                driveServos(pwr);
                break;
            case SPAM_LAUNCH:
                if (currentAngle <= targetAngle + LAUNCH_DECEL_ANGLE)
                {
                    currentState = State.CONTROL_TO_ANGLE;
                    angleController.setPID(P, I, D);
                }
                // intended fall through
            case CONTROL_TO_ANGLE:
                pidPwr = angleController.calculate(currentAngle, targetAngle);
                // Output Clamp (Safety)
                pwr = Range.clip( pidPwr, -currentControlLimit, currentControlLimit);
                driveServos(pwr);
                break;
//            case SPAM_LAUNCH:
//                pwr = -LAUNCHING_POWER;
//                driveServos(pwr);
//                // Switch to PID control when we get close to the target to "brake"
//                if (currentAngle <= targetAngle + LAUNCH_DECEL_ANGLE)
//                {
//                    currentControlLimit = INITIAL_CONTROL_POWER;
//                    currentState = State.CONTROL_TO_ANGLE;
//                    angleController.setPID(P, I, D);
//                }
//                break;
            case SEQUENTIAL_LAUNCH:
                // use normal PID control
                pidPwr = angleController.calculate(currentAngle, targetAngle);
                pwr = Range.clip( pidPwr, -currentControlLimit, currentControlLimit);
                driveServos(pwr);

                // finished current launch?
                if (isAtTarget())
                {
                    if (!waitingForPause)
                    {
                        launchPauseTimer.reset();
                        waitingForPause = true;
                    }
                    else if (launchPauseTimer.seconds() >= MULTI_SHOT_DELAY)
                    {
                        waitingForPause = false;
                        if (launchesRemaining > 0)
                        {
                            startNextLaunch();
                        }
                        else
                        {
                            angleController.setPID(P, I, D);
                            currentState = State.CONTROL_TO_ANGLE;
                        }
                    }
                }

                break;
        }
        lastAppliedPower = pwr;
        lastPidPower = pidPwr;
        if (DEBUG_LIFTING_TURNSTILE || SHOW_DEBUG_ALL)
        {
            telemetry.addData("Turnstile State", currentState.name());
            telemetry.addData("Turnstile Angle", currentAngle);
            telemetry.addData("Turnstile Target", targetAngle );
            telemetry.addData("Turnstile currentControlLimit", currentControlLimit);
            telemetry.addData("Turnstile Error: ", targetAngle - currentAngle);
            telemetry.addData("Turnstile Power", pwr);
            telemetry.addData("Turnstile PID Pwr Calc", pidPwr);
            telemetry.addData("Limit Switch Pressed", limitSwitchPressed);
            telemetry.addData("Launches Remaining", launchesRemaining);
        }
    }

    // Helper methods to keep the state machine clean
    private void driveServos(double pwr)
    {
        indexerServo1.setPower(pwr);
        indexerServo2.setPower(pwr);
    }

    private void stopServos()
    {
        driveServos(0);
    }

    private void finalizeHome()
    {
        indexMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        indexMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        currentAngle = 0;
        targetAngle = 0;
        startingAngle = 0;
        isHomed = true;
    }
}
