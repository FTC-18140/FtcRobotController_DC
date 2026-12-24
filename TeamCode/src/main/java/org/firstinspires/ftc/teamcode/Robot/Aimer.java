package org.firstinspires.ftc.teamcode.Robot;

import static org.firstinspires.ftc.teamcode.TelemetryConfig.DEBUG_TURRET;
import static org.firstinspires.ftc.teamcode.TelemetryConfig.SHOW_DEBUG_ALL;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Robot.Auto.AutoRedDepot_12;
import org.firstinspires.ftc.teamcode.Utilities.PIDController;
import org.firstinspires.ftc.teamcode.Utilities.BufferedDataLoggable;
import org.firstinspires.ftc.teamcode.Utilities.BufferedDataLogger;
import org.firstinspires.ftc.teamcode.Utilities.ThresholdMotor;

@Config
public class Aimer implements BufferedDataLoggable
{

    private DcMotorEx turret = null;
    private ThresholdMotor turretWriter = null;
    private DcMotorEx turretEnc = null;
    private PIDController turretAimPID = null;
    private Telemetry telemetry = null;
    private double currentAngle = 0.0;
    private double startingAngle = 0.0;
    private double targetAngle = 0.0;
    private Aimer.State currentState = State.SEEKING_ANGLE;
    private boolean enter = true;
    private AimSolution solution = new AimSolution(0.0, 0.0);
    private double wrapTargetAngle = 0.0;

    private double manualPower = 0.0;
    private double lastPidOutput = 0.0;
    private double lastFeedforwardOutput = 0.0;
    private double lastAppliedPower = 0.0;
    private boolean startupPowerLimitActive = false;
    private long startupPowerLimitStartNanos = 0L;
    private BufferedDataLogger.Field stateLog;
    private BufferedDataLogger.Field currentAngleLog;
    private BufferedDataLogger.Field targetAngleLog;
    private BufferedDataLogger.Field angleErrorLog;
    private BufferedDataLogger.Field pidOutputLog;
    private BufferedDataLogger.Field feedforwardLog;
    private BufferedDataLogger.Field appliedPowerLog;
    private BufferedDataLogger.Field atTargetLog;

//    public static double P = 0.0136, I = 0.0, D = 0.001645;
    public static double P=0.04, I=0, D=0.003;
    public static double TURRET_DEGREES_PER_ENCODER_TICK = (double) 1 / 8192.0 * 360.0 * 16 / 100;
    public static double TURRET_POWER_THRESHOLD = 0.005;
    public static double MAX_POWER = 0.6;
    /** Initial power ceiling for the first automatic turret move after init. */
    public static double STARTUP_INITIAL_MAX_POWER = 0.12;
    /** Rate at which the startup ceiling increases to MAX_POWER, in power units per second. */
    public static double STARTUP_POWER_RAMP_PER_SECOND = 0.8;

    public static double TURRET_ANGLE_TOLERANCE = 3.5;
    public static double TURRET_CCW_LIMIT = -90;
    public static double TURRET_CW_LIMIT = 270 + TURRET_CCW_LIMIT;
    public static double KV_ROT = 0.004;
    public static double WRAP_VELOCITY = 90.0;
    public static double MAX_WRAPPING_TIME_SECONDS = 0.75; // Timeout after 750ms
    private long wrappingStartTimeNanos = 0L;

    public enum State
    {STOP, HOLDING, SEEKING_ANGLE, MANUAL_CONTROL, WRAPPING}

    public static String STARTING_ANGLE_KEY = AutoRedDepot_12.TURRET_ENDING_ANGLE_AUTO_KEY;

    public void init(HardwareMap hwMap, Telemetry telem)
    {
        telemetry = telem;
        startingAngle = (double) OpMode.blackboard.getOrDefault(STARTING_ANGLE_KEY, (double) 0);
        targetAngle = startingAngle;
        turretAimPID = new PIDController(P, I, D);

        try
        {
            turret = hwMap.get(DcMotorEx.class, "turret");
            turret.setDirection(DcMotor.Direction.REVERSE);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            turretWriter = new ThresholdMotor(turret, TURRET_POWER_THRESHOLD);

            turretEnc = hwMap.get(DcMotorEx.class, "rightBack");
            turretEnc.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turretEnc.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        catch (RuntimeException e)
        {
            telemetry.addData("Turret hardware not found", e.getMessage());
        }
    }

    @Override
    public void registerLogFields(BufferedDataLogger logger)
    {
        stateLog = logger.registerField("turret_controller_state");
        currentAngleLog = logger.registerField("turret_encoder_angle_deg");
        targetAngleLog = logger.registerField("turret_controller_target_deg");
        angleErrorLog = logger.registerField("turret_controller_error_deg");
        pidOutputLog = logger.registerField("turret_pid_output");
        feedforwardLog = logger.registerField("turret_feedforward_output");
        appliedPowerLog = logger.registerField("turret_applied_power");
        atTargetLog = logger.registerField("turret_controller_at_target");
    }

    @Override
    public void logData(BufferedDataLogger logger)
    {
        logger.set(stateLog, currentState.ordinal());
        logger.set(currentAngleLog, currentAngle);
        logger.set(targetAngleLog, targetAngle);
        logger.set(angleErrorLog, targetAngle - currentAngle);
        logger.set(pidOutputLog, lastPidOutput);
        logger.set(feedforwardLog, lastFeedforwardOutput);
        logger.set(appliedPowerLog, lastAppliedPower);
        logger.set(atTargetLog, isAtTarget() ? 1.0 : 0.0);
    }

    public void seekToAngle(double angle)
    {
        targetAngle = applyHardwareConstraints(angle);
//        telemetry.addData("Deep turret Angle", targetAngle);
        if (currentState != State.WRAPPING)
        {
            changeState(State.SEEKING_ANGLE);
        }
    }
    public double getCurrentAngle()
    {
        return currentAngle;
    }

    public void setAimSolution(AimSolution solution)
    {
        this.solution = solution;
        targetAngle = solution.angle;
        targetAngle = applyHardwareConstraints(targetAngle);
    }

    public void update()
    {
        updateCurrentPosition();
        double power = 0;

        switch (currentState)
        {
            case HOLDING:
                if (enter)
                {
                    enter = false;
                }

                lastFeedforwardOutput = 0;
                turretAimPID.setPID(P, I, D);
                lastPidOutput = turretAimPID.calculate(currentAngle, targetAngle);
                power = lastPidOutput + lastFeedforwardOutput;
                setHardwarePower(power);

                if (!isAtTarget())
                {
                    changeState(State.SEEKING_ANGLE);
                }
                break;
            case SEEKING_ANGLE:
                if (enter)
                {
                    if (!startupPowerLimitActive && startupPowerLimitStartNanos == 0L)
                    {
                        startupPowerLimitActive = true;
                        startupPowerLimitStartNanos = System.nanoTime();
                    }
                    enter = false;
                }
                lastFeedforwardOutput = KV_ROT * solution.velocity;
                turretAimPID.setPID(P, I, D);
                lastPidOutput = turretAimPID.calculate(currentAngle, targetAngle);
                power = lastPidOutput + lastFeedforwardOutput;
                setHardwarePower(power);
//                if (isAtTarget())
//                {
//                    changeState(State.HOLDING);
//                }
                break;
            case MANUAL_CONTROL:
                if (enter)
                {
                    enter = false;
                }
                setHardwarePower(manualPower);
                if (Math.abs(manualPower) < 0.01)
                {
                    changeState(State.HOLDING);
                }
                break;
            case STOP:
                if (enter)
                {
                    enter = false;
                }
                setHardwarePower(0);
                break;
            case WRAPPING:
                if (enter)
                {
                    targetAngle = wrapTargetAngle;
                    wrappingStartTimeNanos = System.nanoTime(); // Record start time
                    enter = false;
                }
                // Safety timeout check: if stuck for too long, abort wrapping
                double wrappingElapsed = (System.nanoTime() - wrappingStartTimeNanos) / 1_000_000_000.0;
                if (wrappingElapsed > MAX_WRAPPING_TIME_SECONDS)
                {
                    changeState(State.SEEKING_ANGLE);
                    break;
                }

                double wrapFeedforwardVelocity = Math.copySign(WRAP_VELOCITY, wrapTargetAngle - currentAngle);
                lastFeedforwardOutput = KV_ROT * wrapFeedforwardVelocity;
                turretAimPID.setPID(P, I, D);
                lastPidOutput = turretAimPID.calculate(currentAngle, targetAngle);
                power = lastPidOutput + lastFeedforwardOutput;
                setHardwarePower(power);
                if (isAtTarget())
                {
                    changeState(State.SEEKING_ANGLE);
                }
                break;
        }
        if (DEBUG_TURRET || SHOW_DEBUG_ALL)
        {
            telemetry.addData("Turret Position", "%.2f", currentAngle);
            telemetry.addData("Turret Target", "%.2f", targetAngle);
            telemetry.addData("Turret PID Power", "%.3f", power);
            telemetry.addData("Turret State", currentState);
        }
    }
    public boolean isAtTarget()
    {
        return Math.abs(currentAngle - targetAngle) < TURRET_ANGLE_TOLERANCE;
    }
    public double getCurrent()
    {
        return turret.getCurrent(CurrentUnit.AMPS);
    }

    public void holdAtCurrentPosition()
    {
        // Lock the target to the current actual angle, ignoring new solver updates
        double distance = solution.distance;
        setAimSolution( new AimSolution(this.currentAngle, 0.0, distance) );
        changeState(State.HOLDING);
    }

    private double applyHardwareConstraints(double desired)
    {
        final double wrapThreshold = 45.0;

        if (currentState == State.WRAPPING)
        {
            if (Math.abs(currentAngle - wrapTargetAngle) >= TURRET_ANGLE_TOLERANCE)
            {
                return wrapTargetAngle;
            }
            changeState(State.SEEKING_ANGLE);
        }

        // Already inside legal region?
        if (desired >= TURRET_CCW_LIMIT && desired <= TURRET_CW_LIMIT)
        {
            return desired;
        }

        // At a stop, interpret the normalized solver angle on the side of that
        // stop. This handles e.g. -130 degrees as 230 degrees when at the CW
        // stop, while retaining the 45 degree hysteresis before wrapping.
        if (currentAngle <= TURRET_CCW_LIMIT + TURRET_ANGLE_TOLERANCE)
        {
            double difference = desired - TURRET_CCW_LIMIT;
            double angleAtCcWStop = difference > 180.0 ? desired - 360.0
                    : difference < -180.0 ? desired + 360.0 : desired;
            if (angleAtCcWStop < TURRET_CCW_LIMIT - wrapThreshold)
            {
                wrapTargetAngle = TURRET_CW_LIMIT;
                changeState(State.WRAPPING);
                return TURRET_CW_LIMIT;
            }
            return TURRET_CCW_LIMIT;
        }

        if (currentAngle >= TURRET_CW_LIMIT - TURRET_ANGLE_TOLERANCE)
        {
            double difference = desired - TURRET_CW_LIMIT;
            double angleAtCwStop = difference > 180.0 ? desired - 360.0
                    : difference < -180.0 ? desired + 360.0 : desired;
            if (angleAtCwStop > TURRET_CW_LIMIT + wrapThreshold)
            {
                wrapTargetAngle = TURRET_CCW_LIMIT;
                changeState(State.WRAPPING);
                return TURRET_CCW_LIMIT;
            }
            return TURRET_CW_LIMIT;
        }

        // Otherwise use nearest legal equivalent
        double best = Double.NaN;
        double bestError = Double.POSITIVE_INFINITY;

        for (int k=-2;k<=2;k++)
        {
            double candidate = desired + 360*k;

            if (candidate >= TURRET_CCW_LIMIT && candidate <= TURRET_CW_LIMIT)
            {
                double err = Math.abs(candidate-currentAngle);

                if (err < bestError)
                {
                    bestError = err;
                    best = candidate;
                }
            }
        }
        if (!Double.isNaN(best))
        {
            return best;
        }

        // If no equivalent angle is strictly inside the legal range, preserve
        // the nearest 360-degree representation before clipping to a hard stop.
        double nearestEquivalent = desired
                + 360.0 * Math.round((currentAngle - desired) / 360.0);
        return Range.clip(nearestEquivalent, TURRET_CCW_LIMIT, TURRET_CW_LIMIT);
    }
    private void updateCurrentPosition()
    {
        double rawDegrees = -turretEnc.getCurrentPosition() * TURRET_DEGREES_PER_ENCODER_TICK;
        currentAngle = rawDegrees + startingAngle;
    }

    private void setHardwarePower(double power)
    {
        double powerLimit = MAX_POWER;
        if (startupPowerLimitActive)
        {
            double elapsedSeconds = (System.nanoTime() - startupPowerLimitStartNanos) / 1_000_000_000.0;
            double startupLimit = STARTUP_INITIAL_MAX_POWER
                    + Math.max(0.0, STARTUP_POWER_RAMP_PER_SECOND) * elapsedSeconds;
            powerLimit = Math.min(MAX_POWER, Math.max(0.0, startupLimit));
            if (powerLimit >= MAX_POWER)
            {
                startupPowerLimitActive = false;
                powerLimit = MAX_POWER;
            }
        }
        lastAppliedPower = Range.clip(power, -powerLimit, powerLimit);
        if (turretWriter != null) {turretWriter.setPower(lastAppliedPower);}
    }

    private void changeState( State newState )
    {
        enter = true;
        currentState = newState;
    }

}
