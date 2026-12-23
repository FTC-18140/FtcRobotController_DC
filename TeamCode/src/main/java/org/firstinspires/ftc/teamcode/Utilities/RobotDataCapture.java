package org.firstinspires.ftc.teamcode.Utilities;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot.ThunderBot2026;

import java.io.File;
import java.io.IOException;

/** Owns the manually controlled start, pause, resume, and save lifecycle. */
public final class RobotDataCapture {
    private static final String FILE_NAME = "robot-log";

    private final ThunderBot2026 robot;
    private final Telemetry telemetry;
    private boolean sessionOpen;
    private boolean recording;
    private boolean savePending;

    public RobotDataCapture(ThunderBot2026 robot, Telemetry telemetry) {
        this.robot = robot;
        this.telemetry = telemetry;
    }

    /** B-button action: start, pause, or resume the current capture. */
    public void toggle() {
        retryPendingSave();
        if (savePending) {
            report("Logging", "Save pending; cannot start another capture");
        } else if (!sessionOpen) {
            robot.startDataCapture();
            sessionOpen = true;
            recording = true;
            report("Logging", "Recording");
        } else if (recording) {
            robot.stopDataCapture();
            recording = false;
            report("Logging", "Paused");
        } else {
            robot.resumeDataCapture();
            recording = true;
            report("Logging", "Recording");
        }
    }

    /** Save on OpMode shutdown, including a capture left paused. */
    public void close() {
        if (sessionOpen || savePending) {
            finish("Log save failed during stop");
            try { telemetry.update(); } catch (RuntimeException ignored) { }
        }
    }

    /** Preserve a capture without replacing the original control-loop failure. */
    public void saveAfterLoopFailure(Throwable loopFailure) {
        if (sessionOpen || savePending) {
            finish("Log save failed after " + loopFailure.getClass().getSimpleName());
        }
    }

    private void retryPendingSave() {
        if (savePending) save("Log save retry failed");
    }

    private void finish(String failureMessage) {
        if (recording) {
            try {
                robot.stopDataCapture();
                recording = false;
            } catch (RuntimeException failure) {
                report(failureMessage, failure);
                return;
            }
        }
        savePending = true;
        sessionOpen = false;
        save(failureMessage);
    }

    private void save(String failureMessage) {
        if (!savePending) return;
        try {
            File savedFile = robot.saveDataCapture(FILE_NAME);
            savePending = false;
            if (savedFile != null) report("Saved log", savedFile.getName());
        } catch (IOException | RuntimeException failure) {
            report(failureMessage, failure);
        }
    }

    private void report(String message, Exception failure) {
        report(message, failure.getMessage());
    }

    private void report(String message, String detail) {
        try {
            telemetry.addData(message, detail);
            telemetry.update();
        } catch (RuntimeException ignored) {
            // Telemetry failures must not disrupt robot control or shutdown.
        }
    }
}
