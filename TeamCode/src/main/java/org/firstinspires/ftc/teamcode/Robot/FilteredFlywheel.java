package org.firstinspires.ftc.teamcode.Robot;

import static org.firstinspires.ftc.teamcode.TelemetryConfig.DEBUG_FLYWHEEL;
import static org.firstinspires.ftc.teamcode.TelemetryConfig.SHOW_DEBUG_ALL;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Utilities.BufferedDataLoggable;
import org.firstinspires.ftc.teamcode.Utilities.BufferedDataLogger;
import org.firstinspires.ftc.teamcode.Utilities.LoopTime;
import org.firstinspires.ftc.teamcode.Utilities.PIDController;
import org.firstinspires.ftc.teamcode.Utilities.ThresholdMotor;

@Config
public class FilteredFlywheel implements BufferedDataLoggable
{
    static final double GOBILDA_MOTOR_STALL_CURRENT = 9.2;
    private static final double ENCODER_TICKS_PER_REVOLUTION = 28.0;
    private double lastRPM = 0;

    // Define the states as an enum
    private enum State
    {
        IDLE,
        CONTROLLING_SPEED,
        POWER
    }

    private State currentState = State.IDLE; // Initial state

    // Hardware and Utilities
    private DcMotorEx launcher = null;
    private DcMotorEx launcherEnc = null;
    private ThresholdMotor launcherWriter = null;
    private PIDController rpmController = null;
    private Telemetry telemetry = null;

    public static double KS = 0.125;
    public static double KV = 0.00034;

    private double P = 0.0012, I = 0.0, D = 0.0;

    public static double MAX_SHOOTER_RPM = 3000.0;
    public static double MIN_SHOOTER_RPM = 1500.0;
    public double FLYWHEEL_RATIO = 1.0;
    public double FLYWHEEL_GEAR_RATIO = 2.0;
    private double currentRpm = 0;
    private double targetRpm = 0;
    private double measuredRpm = 0;
    private double predictedRpm = 0;

    private double estimatedDisturbance = 0.0;  // RPM/sec
    public static double POWER_THRESHOLD = 0.01; // Tunable threshold for power updates

    private double filteredRpm = 0;
    private boolean filterInitialized = false;

    private double appliedPower = 0.0;
    private double lastCurrentDraw = 0.0;
    private double lastObserverInnovation = 0.0;
    private double lastPidOutput = 0.0;
    private double lastFeedforwardOutput = 0.0;
    private String logPrefix = "flywheel";
    private BufferedDataLogger.Field currentRpmLog;
    private BufferedDataLogger.Field measuredRpmLog;
    private BufferedDataLogger.Field predictedRpmLog;
    private BufferedDataLogger.Field targetRpmLog;
    private BufferedDataLogger.Field errorLog;
    private BufferedDataLogger.Field appliedPowerLog;
    private BufferedDataLogger.Field currentDrawLog;
    private BufferedDataLogger.Field disturbanceLog;
    private BufferedDataLogger.Field observerInnovationLog;
    private BufferedDataLogger.Field pidOutputLog;
    private BufferedDataLogger.Field feedforwardLog;

    // Flywheel Model Parameters

    // drag coefficient (1/sec)
    // measured the time constant at 0.41 sec.
    public static double K_DRAG = 1.0/0.41;
    public static double K_POWER = 5725.0;

    public static double OBSERVER_POLE_1 = 0.7;
    public static double OBSERVER_POLE_2 = 0.8;
    private static final double PID_RESET_RPM_CHANGE = 100.0;
    private double A11;
    private double A12;
    private double B1;
    private double L1;
    private double L2;

    public void init(HardwareMap hwMap, Telemetry telem, String motorName, String encoderName)
    {
        telemetry = telem;
        logPrefix = motorName;
        rpmController = new PIDController(P, I, D);
        rpmController.reset();

        launcher = hwMap.get(DcMotorEx.class, motorName);
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Initialize the threshold wrapper
        launcherWriter = new ThresholdMotor(launcher, POWER_THRESHOLD);

        if (!motorName.matches(encoderName))
        {
            launcherEnc = hwMap.get(DcMotorEx.class, encoderName);
        }
    }


    public void setParameters(double p, double i, double d, double gearRatio)
    {
        setPID(p, i, d);
        FLYWHEEL_GEAR_RATIO = gearRatio;

    }

    /**
     * Commands the flywheel to spin up to a target RPM.
     */
    public void setTargetRpm(double rpm)
    {
        // Only reset if we were previously IDLE or changing targets drastically
        if (currentState == State.IDLE || Math.abs(targetRpm - rpm) > PID_RESET_RPM_CHANGE)
        {
            if (rpmController != null)
            {
                rpmController.reset();
            }
            // Also good to reset the filter state so it syncs up cleanly
            if ( currentState ==  State.IDLE )
            {
                filterInitialized = false;
                estimatedDisturbance = 0.0;
            }
        }

//        targetRpm = Range.clip(rpm * FLYWHEEL_RATIO, MIN_SHOOTER_RPM * FLYWHEEL_RATIO, MAX_SHOOTER_RPM * FLYWHEEL_RATIO);
        targetRpm = rpm;
        currentState = State.CONTROLLING_SPEED;
    }

    public double getCurrentDraw()
    {
        return launcher.getCurrent(CurrentUnit.AMPS);
    }

    /**
     * Commands the flywheel to stop.
     */
    public void stop()
    {
        currentState = State.IDLE;

        filterInitialized = false;
        filteredRpm = 0;
        currentRpm = 0;
        appliedPower = 0;
        if (rpmController != null)
        {
            rpmController.reset();
        }
    }
    public double getCurrentRpm()
    {
        return currentRpm;
    }

    public double getTargetRpm()
    {
        return targetRpm;
    }

    public double getError()
    {
        return targetRpm - currentRpm;
    }

    // --- Main Update Method ---

    /**
     * Call this once per loop. It executes the logic for the current state.
     */
    public void update()
    {
//        K_POWER = K_DRAG*1864.0/0.75;
        rpmController.setPID(P, I, D);
        lastCurrentDraw = getCurrentDraw();
        if (lastCurrentDraw >= GOBILDA_MOTOR_STALL_CURRENT)
        {
            telemetry.addData("FLYWHEEL STALLED", 0);
        }

        lastRPM = measuredRpm;
        measuredRpm = getRPM();  // from Encoder -- this is the sensor reading

        double measuredAccel = (measuredRpm - lastRPM) / LoopTime.LOOP_TIME;

        currentRpm = updateRpmFilter(measuredRpm);
//        currentRpm = measuredRpm;

        lastPidOutput = 0.0;
        lastFeedforwardOutput = 0.0;
        switch (currentState)
        {
            case IDLE:
                setPower(0);
                if ( DEBUG_FLYWHEEL || SHOW_DEBUG_ALL)
                {
                    telemetry.addLine("Flywheel stopped.");
                }
                break;
            case CONTROLLING_SPEED:
                setPower(calculatePower());
                break;
            case POWER:
                break;
        }
        if ( DEBUG_FLYWHEEL || SHOW_DEBUG_ALL)
        {
            telemetry.addData("Target RPM", targetRpm);
            telemetry.addData("Measured RPM", measuredRpm);
            telemetry.addData("Predicted RPM", predictedRpm);
            telemetry.addData("Filtered RPM", currentRpm);
            telemetry.addData("Observer Error", measuredRpm-predictedRpm);
            telemetry.addData("Estimated Disturbance", estimatedDisturbance);
            telemetry.addData("Current Draw", lastCurrentDraw);
            telemetry.addData("Requested Power", appliedPower);
        }
    }

    @Override
    public void registerLogFields(BufferedDataLogger logger)
    {
        currentRpmLog = logger.registerField(logPrefix + "_current_rpm");
        measuredRpmLog = logger.registerField(logPrefix + "_measured_rpm");
        predictedRpmLog = logger.registerField(logPrefix + "_predicted_rpm");
        targetRpmLog = logger.registerField(logPrefix + "_target_rpm");
        errorLog = logger.registerField(logPrefix + "_rpm_error");
        appliedPowerLog = logger.registerField(logPrefix + "_applied_power");
        currentDrawLog = logger.registerField(logPrefix + "_current_amps");
        disturbanceLog = logger.registerField(logPrefix + "_estimated_disturbance");
        observerInnovationLog = logger.registerField(logPrefix + "_observer_innovation_rpm");
        pidOutputLog = logger.registerField(logPrefix + "_pid_output");
        feedforwardLog = logger.registerField(logPrefix + "_feedforward_output");
    }

    @Override
    public void logData(BufferedDataLogger logger)
    {
        logger.set(currentRpmLog, currentRpm);
        logger.set(measuredRpmLog, measuredRpm);
        logger.set(predictedRpmLog, predictedRpm);
        logger.set(targetRpmLog, targetRpm);
        logger.set(errorLog, targetRpm - currentRpm);
        logger.set(appliedPowerLog, appliedPower);
        logger.set(currentDrawLog, lastCurrentDraw);
        logger.set(disturbanceLog, estimatedDisturbance);
        logger.set(observerInnovationLog, lastObserverInnovation);
        logger.set(pidOutputLog, lastPidOutput);
        logger.set(feedforwardLog, lastFeedforwardOutput);
    }

    public void setPID(double p, double i, double d)
    {
        P = p;
        I = i;
        D = d;
    }

    public void manual()
    {
        currentState = State.POWER;
    }

    public void setPower(double power)
    {
        appliedPower = power;

        if (launcherWriter != null)
        {
            launcherWriter.setPower(power);
        }
    }

    private double calculatePower()
    {
        lastFeedforwardOutput = KS + KV*targetRpm;

        lastPidOutput = rpmController.calculate(currentRpm, targetRpm);

        telemetry.addData("PID OUTPUT", lastPidOutput);
        telemetry.addData("FEEDFORWARD", lastFeedforwardOutput);

        double clippedPower = lastFeedforwardOutput + lastPidOutput;
        clippedPower = Range.clip(clippedPower, -1.0, 1.0);

        telemetry.addData("CLIPPED", clippedPower);

        return clippedPower;
    }

    private double updateRpmFilter(double measuredRpm)
    {
        if (!filterInitialized)
        {
            filteredRpm = measuredRpm;
            predictedRpm = measuredRpm;
            estimatedDisturbance = 0.0;
            lastObserverInnovation = 0.0;
            filterInitialized = true;
            return filteredRpm;
        }

        //----------------------------------------
        // Update observer parameters (Dashboard tuning)
        //----------------------------------------
        if (!updateObserverParameters())
        {
            filteredRpm = measuredRpm;
            predictedRpm = measuredRpm;
            estimatedDisturbance = 0.0;
            lastObserverInnovation = 0.0;
            return filteredRpm;
        }
        
        //----------------------------------------
        // Prediction
        //----------------------------------------
        predictedRpm = A11*filteredRpm + A12*estimatedDisturbance + B1*appliedPower;
        double predictedDisturbance = estimatedDisturbance;

        //----------------------------------------
        // Innovation
        //----------------------------------------
        double error = measuredRpm - predictedRpm;
        lastObserverInnovation = error;

        //----------------------------------------
        // Correction
        //----------------------------------------
        filteredRpm = predictedRpm + L1 * error;
        estimatedDisturbance = predictedDisturbance + L2 * error;

        return filteredRpm;
    }

    private boolean updateObserverParameters()
    {
        double dt = LoopTime.LOOP_TIME;

        if (!Double.isFinite(dt) || dt <= 1e-4 ||
                !Double.isFinite(K_DRAG) || K_DRAG <= 0 ||
                !Double.isFinite(K_POWER) ||
                !Double.isFinite(OBSERVER_POLE_1) ||
                !Double.isFinite(OBSERVER_POLE_2))
        {
            return false;
        }

        A11 = Math.exp(-K_DRAG * dt);
        A12 = (1.0 - A11) / K_DRAG;
        B1  = K_POWER * A12;

        if (!Double.isFinite(A11) ||
                !Double.isFinite(A12) || Math.abs(A12) < 1e-9 ||
                !Double.isFinite(B1))
        {
            return false;
        }

        // Observer poles (Dashboard tunable)
        double p1 = OBSERVER_POLE_1;
        double p2 = OBSERVER_POLE_2;

        // These are discrete-time observer poles; keep them inside the unit circle.
        if (Math.abs(p1) >= 1.0 || Math.abs(p2) >= 1.0)
        {
            return false;
        }

        L1 = A11 + 1.0 - (p1 + p2);
        L2 = (p1 * p2 - A11 + L1) / A12;

        return Double.isFinite(L1) && Double.isFinite(L2);

    }
    private double getRPM()
    {
        double tps;
        if (null != launcherEnc)
        {
            tps = launcherEnc.getVelocity();
        }
        else
        {
            tps = launcher.getVelocity();
        }
        return (tps * 60.0) / (ENCODER_TICKS_PER_REVOLUTION * FLYWHEEL_GEAR_RATIO);
    }
}
