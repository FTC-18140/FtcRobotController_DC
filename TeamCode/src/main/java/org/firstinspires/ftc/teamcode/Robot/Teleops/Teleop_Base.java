package org.firstinspires.ftc.teamcode.Robot.Teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.io.File;
import java.io.IOException;

import org.firstinspires.ftc.teamcode.Robot.ThunderBot2026;
import org.firstinspires.ftc.teamcode.Robot.TransferFacade;
import org.firstinspires.ftc.teamcode.Utilities.TBDGamepad;

@Config
public abstract class Teleop_Base extends OpMode
{
    protected abstract ThunderBot2026.Alliance_Color getAlliance();

    public static final String MATCH_TELEOP_GROUP = "AAAMatchTeleops";
    public TelemetryPacket p = new TelemetryPacket(true);

    ThunderBot2026.Alliance_Color alliance = ThunderBot2026.Alliance_Color.BLUE;

    FtcDashboard dashboard = FtcDashboard.getInstance();
    private TBDGamepad theGamepad1 = null;
    private TBDGamepad theGamepad2 = null;

    ThunderBot2026 robot = new ThunderBot2026();
    private boolean preSpinUp = true;
    double manualAngle;
    ElapsedTime loopTimer = new ElapsedTime( ElapsedTime.Resolution.MILLISECONDS);

    public static double STEP_CHANGE = 8;

    private boolean loggingActive = false;
    // The capture has stopped, but its buffered samples still need a successful save.
    private boolean savePending = false;
    private boolean launchDone = true;
    private boolean loggingReady = true;


    /**
     * Performs hardware mapping, initializes robot subsystems,
     * and sets default gamepad configurations.
     */
    @Override
    public void init()
    {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        robot.init(hardwareMap, telemetry, null);

        theGamepad1 = new TBDGamepad(gamepad1);
        theGamepad2 = new TBDGamepad(gamepad2);
        theGamepad1.setLedColor(TBDGamepad.Colors.ORANGE);
        theGamepad2.setLedColor(TBDGamepad.Colors.BLUE);
        theGamepad1.init(telemetry);
        theGamepad2.init(telemetry);
        // Tell the driver that initialization is complete.

        telemetry.addData("Status", "Initialized");
        telemetry.update();
        theGamepad1.setLedColor(TBDGamepad.Colors.YELLOW);
    }

    public void start()
    {
        robot.runtime.reset();
        robot.setColor(getAlliance());
        loopTimer.reset();
    }

    /** Start recording robot performance data in memory. */
    protected final void startRobotDataCapture()
    {
        // Do not overwrite a capture that could not be saved on an earlier attempt.
        if (loggingActive || savePending)
        {
            return;
        }
        robot.startDataCapture();
        loggingActive = true;
    }

    /** Stop recording and save the capture to the Control Hub. */
    protected final File stopAndSaveRobotDataCapture(String fileName) throws IOException
    {
        if (loggingActive)
        {
            robot.stopDataCapture();
            loggingActive = false;
            savePending = true;
        }

        if (!savePending)
        {
            return null;
        }

        File savedFile = robot.saveDataCapture(fileName);
        savePending = false;
        return savedFile;
    }

    /**
     * Main control loop executed repeatedly while the OpMode is running.
     * Logic is partitioned into functional blocks: Drive, Intake, Launcher, and Indexer.
     */
    @Override
    public void loop()
    {
        try
        {
            runTeleopLoop();
        }
        catch (RuntimeException | Error loopFailure)
        {
            saveCaptureAfterLoopFailure(loopFailure);
            throw loopFailure;
        }
    }

    private void runTeleopLoop()
    {
        // A prior save may have failed transiently (for example, while the Control Hub
        // filesystem was busy). Retry once on a later loop without restarting capture.
        if (savePending)
        {
            try
            {
                File savedFile = stopAndSaveRobotDataCapture("shot-snapshot");
                if (savedFile != null)
                {
                    telemetry.addData("Saved log", savedFile.getName());
                }
            }
            catch (IOException e)
            {
                reportLogSaveFailure("Log save retry failed", e);
            }
        }

        telemetry.addData("Loop Time", loopTimer.seconds());
        loopTimer.reset();
        /*
         * GAMEPAD 1 (DRIVER) CONTROLS:
         * --------------------------------------------------------------------------------------
         * ACTION                 | INPUT               | DESCRIPTION
         * -----------------------|---------------------|---------------------------------------
         * Drive Translation      | Left Stick (Y, X)   | Field-centric movement (Forward/Strafe)
         * Drive Rotation         | Right Stick X       | Standard rotation (Turn)
         * -----------------------|---------------------|---------------------------------------
         * Turbo Mode             | Left Trigger        | Increases drive speed to MAX_SPEED
         * Slow Mode              | Right Trigger       | Decreases drive speed to MIN_SPEED
         * High-Sens Turn         | Left Bumper         | Increases rotation sensitivity to 100%
         * -----------------------|---------------------|---------------------------------------
         * Reset Pose             | D-Pad Up            | Resets field-centric heading/position
         * -----------------------|---------------------|---------------------------------------
         * Intake Start           | Button X            | Activates intake (shared with GP2)
         * Intake Stop            | Button B            | Stops intake (shared with GP2)
         * Intake Reverse (Spit)  | Button A            | Reverses intake (shared with GP2)
         * --------------------------------------------------------------------------------------
         */

        /*
         * GAMEPAD 2 (OPERATOR) CONTROLS:
         * --------------------------------------------------------------------------------------
         * ACTION                 | INPUT               | DESCRIPTION
         * -----------------------|---------------------|---------------------------------------
         * Toggle Aiming Mode     | Right Stick Button  | Switches between Main (Auto) and Manual
         * Home Turret            | D-Pad Up            | Resets turret to zero/home position
         * -----------------------|---------------------|---------------------------------------
         * Toggle Idle Flywheel   | D-Pad Down          | Toggles low-speed "Pre-Spin" state
         * Charge Flywheel        | Left Trigger        | Full power spin-up for firing
         * Launch Single          | Right Trigger       | Launches one game piece
         * -----------------------|---------------------|---------------------------------------
         * Launch All             | Right Bumper        | Rapidly launches all available pieces
         * Toggle Launch Override | Left Bumper         | Enables/Disables manual launch control
         * Cycle Indexer          | D-Pad Left/Right    | Manually moves turnstile slots
         * Home Indexer           | Left Stick Button   | Adjusts indexer to home position
         * -----------------------|---------------------|---------------------------------------
         * Intake Controls        | Buttons X, B, A     | Shared with GP1 (Start, Stop, Spit)
         * --------------------------------------------------------------------------------------
         */

        // --- 1. CORE UPDATES ---
        // Refresh robot hardware states and process gamepad debounce logic.
        robot.update();
        theGamepad1.update();
        theGamepad2.update();

        // --- 2. DRIVER NOTIFICATIONS (END-GAME) ---
        // Pulse controllers during the last 30 seconds of the match to alert drivers
        if (robot.runtime.seconds() >= 115 && robot.runtime.seconds() < 125)
        {
            if (Math.ceil(robot.runtime.seconds() * 2) % 2 == 1)
            {
//                theGamepad1.blipDriver();
//                theGamepad2.blipDriver();
            }
        }

        // --- 3. DRIVE CONTROLS (GAMEPAD 1) ---
        double forward = -theGamepad1.getLeftY();
        double strafe = -theGamepad1.getLeftX();
        double turn = theGamepad1.getRightX();
        double speed = ThunderBot2026.DEFAULT_SPEED;
        double turnFactor = 0.7;

        // Speed modifiers
        if (theGamepad1.getTriggerBoolean(TBDGamepad.Trigger.RIGHT_TRIGGER))
        {
            speed = ThunderBot2026.MIN_SPEED; // Slow mode
        }
        else if (theGamepad1.getTriggerBoolean(TBDGamepad.Trigger.LEFT_TRIGGER))
        {
            speed = ThunderBot2026.MAX_SPEED; // Turbo mode
        }

        // Handling turn sensitivity
        if (theGamepad1.getButtonPressed(TBDGamepad.Button.LEFT_BUMPER))
        {
            turnFactor = 1.0;
        }

        // Field-centric reset and utilities
        if (theGamepad1.getButton(TBDGamepad.Button.DPAD_UP))
        {
            robot.resetHeadingAndPosition();
        }

        // Apply movement to drivetrain
        robot.drive(forward, strafe, turn * turnFactor, speed);

        // --- 4. INTAKE CONTROLS (SHARED) ---
        // Both Driver and Operator can control the intake
        if (theGamepad2.getButton(TBDGamepad.Button.X) || theGamepad1.getButton(TBDGamepad.Button.X))
        {
            robot.intakeStart();
        }
        else if (theGamepad2.getButton(TBDGamepad.Button.B) || theGamepad1.getButton(TBDGamepad.Button.B))
        {
            robot.intakeStop();
        }
        else if (theGamepad2.getButton(TBDGamepad.Button.A) || theGamepad1.getButton(TBDGamepad.Button.A))
        {
            robot.intake.spit();
        }

        // --- 5. LAUNCHER & TURRET CONTROLS (GAMEPAD 2) ---

        // Turret Homing/Reset
        if (theGamepad2.getButton(TBDGamepad.Button.DPAD_UP))
        {
            if (robot.resetTurret())
            {
                theGamepad2.blipDriver();
            }
        }

        // Aiming Mode Selection: Toggle between MAIN (Auto) and MANUAL
        if (theGamepad2.getButtonPressed(TBDGamepad.Button.RIGHT_STICK_BUTTON))
        {
            robot.launcher.toggleAim();
        }

        // Handle Manual Aiming Inputs ONLY if manually Aiming
        if ( robot.launcher.isManualAiming())
        {
            if ( theGamepad2.getRightX() < -0.9)
            {
                manualAngle = robot.launcher.getTurretAngle() - STEP_CHANGE;
                robot.launcher.moveAimingTarget(STEP_CHANGE);
            }
            else if ( theGamepad2.getRightX() > 0.9)
            {
                manualAngle = robot.launcher.getTurretAngle() + STEP_CHANGE;
                robot.launcher.moveAimingTarget(-STEP_CHANGE);
            }
            telemetry.addData("Manual Angle", manualAngle);
        }

        // Toggle idle state
        if (theGamepad2.getButtonPressed(TBDGamepad.Button.DPAD_DOWN))
        {
            preSpinUp = !preSpinUp;
        }

        // Flywheel Power Management
        // 1. Trigger held: High power tracking the goal distance
        if (theGamepad2.getTriggerBoolean(TBDGamepad.Trigger.LEFT_TRIGGER))
        {
            if ( !loggingActive && !savePending && loggingReady )
            {
                startRobotDataCapture();
            }
            loggingReady = false;

            robot.charge(); // Mode -> DISTANCE. Targets update every loop as robot moves.
        }
        else
        {
            if (preSpinUp)
            {
                robot.chargeLow(); // Mode -> STATIC. Steady 1800 RPM.
            }
            else
            {
                robot.chargeStop(); // Mode -> OFF. Motors float.
            }
            loggingReady = true;

        }

        // Shooting and Indexer Commands
        if (theGamepad2.getTriggerPressed(TBDGamepad.Trigger.RIGHT_TRIGGER))
        {
            robot.launch();
        }
        // --- MANUAL INDEXER MODE ---
        if (theGamepad2.getButtonPressed(TBDGamepad.Button.LEFT_BUMPER))
        {
            robot.indexer.overrideLaunching(!robot.indexer.isOverridden());
        }

        // Launch All
        if (theGamepad2.getButtonPressed(TBDGamepad.Button.RIGHT_BUMPER))
        {
            launchDone = !robot.launchAll();
            theGamepad2.blipDriver();
        }
        else
        {
            // Discrete manual movements
            if (theGamepad2.getButtonPressed(TBDGamepad.Button.DPAD_LEFT))
            {
                robot.indexer.cycle(-1);
            }
            else if (theGamepad2.getButtonPressed(TBDGamepad.Button.DPAD_RIGHT))
            {
                robot.indexer.cycle(1);
            }
            else if (theGamepad2.getButton(TBDGamepad.Button.LEFT_STICK_BUTTON))
            {
                robot.indexer.adjustToThird();
            }
        }

        if (!launchDone && robot.indexer.getCurrentState() == TransferFacade.State.IDLE)
        {
            launchDone = true;
            if (loggingActive || savePending)
            {
                try
                {
                    File savedFile = stopAndSaveRobotDataCapture("shot-snapshot");
                    if (savedFile != null)
                    {
                        telemetry.addData("Saved log", savedFile.getName());
                    }
                }
                catch (IOException e)
                {
                    reportLogSaveFailure("Log save failed", e);
                }
            }
        }

        // --- 7. FINAL UPDATES & TELEMETRY ---
//        robot.drive.localizer.update();
        dashboard.sendTelemetryPacket(p);

    }

    /** Try to preserve an active or pending capture when the OpMode is stopped normally. */
    @Override
    public void stop()
    {
        if (!loggingActive && !savePending)
        {
            return;
        }

        try
        {
            File savedFile = stopAndSaveRobotDataCapture("shot-snapshot");
            if (savedFile != null)
            {
                telemetry.addData("Saved log", savedFile.getName());
                telemetry.update();
            }
        }
        catch (IOException | RuntimeException e)
        {
            reportLogSaveFailure("Log save failed during stop", e);
        }
    }

    /** Best-effort save before allowing the SDK to report the original loop failure. */
    private void saveCaptureAfterLoopFailure(Throwable loopFailure)
    {
        if (!loggingActive && !savePending)
        {
            return;
        }

        try
        {
            File savedFile = stopAndSaveRobotDataCapture("shot-snapshot");
            if (savedFile != null)
            {
                telemetry.addData("Saved log after loop failure", savedFile.getName());
            }
        }
        catch (IOException | RuntimeException saveFailure)
        {
            reportLogSaveFailure("Log save failed after " + loopFailure.getClass().getSimpleName(), saveFailure);
        }
    }

    /** Keep telemetry trouble from masking the original control-loop or save failure. */
    private void reportLogSaveFailure(String message, Exception failure)
    {
        try
        {
            telemetry.addData(message, failure.getMessage());
            telemetry.update();
        }
        catch (RuntimeException ignored)
        {
            // The buffered capture remains pending and can be retried later if the OpMode continues.
        }
    }

}
