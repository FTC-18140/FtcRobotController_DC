package org.firstinspires.ftc.teamcode.Utilities;

/**
 * Implemented by a subsystem that contributes values to a
 * {@link BufferedDataLogger} sample.
 *
 * <p>Register fields once during initialization. Call {@link #logData} while
 * the shared logger sample is open; implementations should only pass values
 * they already have and must not begin or commit the sample themselves.</p>
 */
public interface BufferedDataLoggable {
    /** Register this subsystem's CSV columns and retain the returned fields. */
    void registerLogFields(BufferedDataLogger logger);

    /** Set this subsystem's values in the currently open sample. */
    void logData(BufferedDataLogger logger);
}
