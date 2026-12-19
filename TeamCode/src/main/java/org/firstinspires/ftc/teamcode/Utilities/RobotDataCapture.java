package org.firstinspires.ftc.teamcode.Utilities;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.Robot.ThunderBot2026;

import java.io.File;
import java.io.IOException;

/** Owns the start, stop, retry, and save lifecycle for one robot data capture. */
public final class RobotDataCapture {
    private static final String FILE_NAME = "shot-snapshot";
    private static final long POST_SHOT_CAPTURE_NANOS = 1_500_000_000L;

    private final ThunderBot2026 robot;
    private final Telemetry telemetry;

    private boolean active;
    private boolean savePending;
    private boolean armed = true;
    private long shotFinishedAtNanos;

    public RobotDataCapture(ThunderBot2026 robot, Telemetry telemetry) {
        this.robot = robot;
        this.telemetry = telemetry;
    }

    /** Update capture state from driver intent and the shot completion event. */
    public void update(boolean captureRequested, boolean shotFinished) {
        retryPendingSave();

        if (!captureRequested) {
            armed = true;
        } else if (armed) {
            armed = false;
            if (!active && !savePending) {
                robot.startDataCapture();
                active = true;
            }
        }

        if (shotFinished && active && shotFinishedAtNanos == 0) {
            shotFinishedAtNanos = System.nanoTime();
        }

        if (active && shotFinishedAtNanos != 0
                && System.nanoTime() - shotFinishedAtNanos >= POST_SHOT_CAPTURE_NANOS) {
            finish("Log save failed");
        }
    }

    /** Best-effort save when the OpMode stops normally. */
    public void close() {
        if (active || savePending) {
            finish("Log save failed during stop");
            try {
                telemetry.update();
            } catch (RuntimeException ignored) {
                // A telemetry failure must not interrupt OpMode shutdown.
            }
        }
    }

    /** Preserve the capture without replacing the original control-loop failure. */
    public void saveAfterLoopFailure(Throwable loopFailure) {
        if (active || savePending) {
            finish("Log save failed after " + loopFailure.getClass().getSimpleName());
        }
    }

    private void retryPendingSave() {
        if (savePending) {
            save("Log save retry failed");
        }
    }

    private void finish(String failureMessage) {
        if (active) {
            try {
                robot.stopDataCapture();
                active = false;
                shotFinishedAtNanos = 0;
                savePending = true;
            } catch (RuntimeException failure) {
                report(failureMessage, failure);
                return;
            }
        }
        save(failureMessage);
    }

    private void save(String failureMessage) {
        if (!savePending) {
            return;
        }
        try {
            File savedFile = robot.saveDataCapture(FILE_NAME);
            savePending = false;
            if (savedFile != null) {
                telemetry.addData("Saved log", savedFile.getName());
            }
        } catch (IOException | RuntimeException failure) {
            report(failureMessage, failure);
        }
    }

    private void report(String message, Exception failure) {
        try {
            telemetry.addData(message, failure.getMessage());
            telemetry.update();
        } catch (RuntimeException ignored) {
            // Keep the buffered capture pending so a later update can retry it.
        }
    }
}
