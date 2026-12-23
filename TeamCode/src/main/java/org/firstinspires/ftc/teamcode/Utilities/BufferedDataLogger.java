package org.firstinspires.ftc.teamcode.Utilities;

import android.os.Environment;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.Writer;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Fixed-capacity, in-memory CSV recorder. Recording performs no file I/O and
 * never accesses FTC hardware; callers pass in values they have already read
 * or computed during the OpMode loop.
 *
 * <p>Fields are registered during initialization. Each OpMode loop opens one
 * sample, and any number of subsystems can fill their own fields before that
 * sample is committed. When the buffer fills, the oldest sample is overwritten
 * so the recorder retains the most recent {@code capacity} samples.</p>
 */
public final class BufferedDataLogger {
    private final int capacity;
    private final List<String> columnNames = new ArrayList<>();

    private long[] elapsedNanos;
    private double[][] samples;
    private double[] pendingSample;

    private int startIndex;
    private int size;
    private long overwrittenSamples;
    private long startTimeNanos;
    private long pausedAtNanos;
    private long pendingElapsedNanos;
    private boolean recording;
    private boolean sampleOpen;
    private boolean schemaLocked;

    /** Handle identifying one registered CSV field. */
    public static final class Field {
        private final BufferedDataLogger owner;
        private final int index;

        private Field(BufferedDataLogger owner, int index) {
            this.owner = owner;
            this.index = index;
        }
    }

    /**
     * @param capacity maximum number of samples to keep in memory
     */
    public BufferedDataLogger(int capacity) {
        if (capacity <= 0) {
            throw new IllegalArgumentException("Capacity must be positive");
        }
        this.capacity = capacity;
    }

    /**
     * Register a CSV column. Call during initialization, before the first
     * {@link #start()}. The returned handle can be retained by its subsystem.
     */
    public Field registerField(String columnName) {
        if (schemaLocked) {
            throw new IllegalStateException("Fields must be registered before recording starts");
        }
        if (columnName == null || columnName.length() == 0) {
            throw new IllegalArgumentException("Column name cannot be empty");
        }
        if (columnNames.contains(columnName)) {
            throw new IllegalArgumentException("Duplicate column name: " + columnName);
        }

        int index = columnNames.size();
        columnNames.add(columnName);
        return new Field(this, index);
    }

    /** Start a new capture, clearing any samples from the previous capture. */
    public void start() {
        if (sampleOpen) {
            throw new IllegalStateException("Cannot start while a sample is open");
        }
        if (columnNames.isEmpty()) {
            throw new IllegalStateException("Register at least one field before starting");
        }

        if (!schemaLocked) {
            elapsedNanos = new long[capacity];
            samples = new double[capacity][columnNames.size()];
            pendingSample = new double[columnNames.size()];
            schemaLocked = true;
        }

        startIndex = 0;
        size = 0;
        overwrittenSamples = 0;
        startTimeNanos = System.nanoTime();
        pausedAtNanos = 0;
        recording = true;
    }

    /** Stop capture. Buffered samples remain available for writing. */
    public void stop() {
        if (recording) {
            pausedAtNanos = System.nanoTime();
        }
        recording = false;
        sampleOpen = false;
    }

    /** Resume a paused capture without clearing samples or excluding pause time. */
    public void resume() {
        if (!schemaLocked || pausedAtNanos == 0) {
            throw new IllegalStateException("No paused capture to resume");
        }
        pausedAtNanos = 0;
        recording = true;
    }

    /**
     * Begin one row for the current OpMode loop. This is a no-op when capture
     * is stopped, so callers can keep the same loop structure at all times.
     */
    public void beginSample() {
        if (!recording) {
            return;
        }
        if (sampleOpen) {
            throw new IllegalStateException("Previous sample has not been committed");
        }
        Arrays.fill(pendingSample, Double.NaN);
        pendingElapsedNanos = System.nanoTime() - startTimeNanos;
        sampleOpen = true;
    }

    /**
     * Set one field in the open row. Calls made outside an active sample are
     * ignored, allowing subsystems to contribute on every loop.
     */
    public void set(Field field, double value) {
        checkField(field);
        if (sampleOpen) {
            pendingSample[field.index] = value;
        }
    }

    /**
     * Commit the shared row to the in-memory buffer. Returns false when capture
     * is stopped; otherwise returns true.
     */
    public boolean endSample() {
        if (!recording) {
            sampleOpen = false;
            return false;
        }
        if (!sampleOpen) {
            throw new IllegalStateException("Call beginSample() before endSample()");
        }

        int index;
        if (size < capacity) {
            index = (startIndex + size) % capacity;
            size++;
        } else {
            index = startIndex;
            startIndex = (startIndex + 1) % capacity;
            overwrittenSamples++;
        }

        elapsedNanos[index] = pendingElapsedNanos;
        System.arraycopy(pendingSample, 0, samples[index], 0, pendingSample.length);
        sampleOpen = false;
        return true;
    }

    private void checkField(Field field) {
        if (field == null || field.owner != this || field.index < 0 || field.index >= columnNames.size()) {
            throw new IllegalArgumentException("Field was not registered with this logger");
        }
    }

    public boolean isRecording() {
        return recording;
    }

    public int getRecordedCount() {
        return size;
    }

    /** Number of old samples overwritten because the fixed buffer filled. */
    public long getOverwrittenSampleCount() {
        return overwrittenSamples;
    }

    /**
     * Save the stopped capture to the FTC shared-storage data folder:
     * {@code <external-storage>/FIRST/DataLogger}.
     *
     * <p>The requested name may include a {@code .csv} suffix. Unsafe filename
     * characters are replaced, and an incrementing suffix is used if a file
     * with that name already exists, so earlier captures are never overwritten.</p>
     *
     * @param requestedName desired file name, with or without the {@code .csv} suffix
     * @return the file written
     * @throws IOException if storage is unavailable, the directory is not writable,
     *                     or the file cannot be written
     */
    public File saveToControlHub(String requestedName) throws IOException {
        ensureStopped();
        if (requestedName == null || requestedName.trim().length() == 0) {
            throw new IllegalArgumentException("File name cannot be empty");
        }
        if (!Environment.MEDIA_MOUNTED.equals(Environment.getExternalStorageState())) {
            throw new IOException("Shared external storage is not mounted writable");
        }

        File directory = new File(Environment.getExternalStorageDirectory(), "FIRST/DataLogger");
        if (!directory.isDirectory() && !directory.mkdirs() && !directory.isDirectory()) {
            throw new IOException("Could not create data logger directory: " + directory.getAbsolutePath());
        }
        if (!directory.canWrite()) {
            throw new IOException("Data logger directory is not writable: " + directory.getAbsolutePath());
        }

        String baseName = sanitizeFileName(requestedName.trim());
        if (baseName.toLowerCase(java.util.Locale.US).endsWith(".csv")) {
            baseName = baseName.substring(0, baseName.length() - 4);
        }
        if (baseName.length() == 0 || ".".equals(baseName) || "..".equals(baseName)) {
            throw new IllegalArgumentException("File name must contain usable characters");
        }

        File outputFile = new File(directory, baseName + ".csv");
        int suffix = 1;
        while (!outputFile.createNewFile()) {
            outputFile = new File(directory, baseName + "-" + suffix + ".csv");
            suffix++;
        }

        try (BufferedWriter writer = new BufferedWriter(new FileWriter(outputFile))) {
            writeCsv(writer);
        }
        return outputFile;
    }

    private static String sanitizeFileName(String requestedName) {
        StringBuilder safeName = new StringBuilder(requestedName.length());
        for (int i = 0; i < requestedName.length(); i++) {
            char c = requestedName.charAt(i);
            boolean safe = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z')
                    || (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.';
            safeName.append(safe ? c : '_');
        }
        return safeName.toString();
    }

    private void ensureStopped() {
        if (recording || sampleOpen) {
            throw new IllegalStateException("Stop recording before writing the buffer");
        }
    }

    /**
     * Write captured samples in chronological order as CSV. Call after
     * {@link #stop()} so the capture loop does not perform file I/O. The caller
     * owns and closes the writer.
     */
    public void writeCsv(Writer writer) throws IOException {
        if (writer == null) {
            throw new IllegalArgumentException("Writer cannot be null");
        }
        ensureStopped();

        writer.write("elapsed_ns");
        for (String columnName : columnNames) {
            writer.write(',');
            writeCsvField(writer, columnName);
        }
        writer.write('\n');

        for (int row = 0; row < size; row++) {
            int index = (startIndex + row) % capacity;
            writer.write(Long.toString(elapsedNanos[index]));
            for (int col = 0; col < columnNames.size(); col++) {
                writer.write(',');
                writer.write(Double.toString(samples[index][col]));
            }
            writer.write('\n');
        }
        writer.flush();
    }

    private static void writeCsvField(Writer writer, String value) throws IOException {
        boolean quote = value.indexOf(',') >= 0 || value.indexOf('"') >= 0
                || value.indexOf('\n') >= 0 || value.indexOf('\r') >= 0;
        if (quote) {
            writer.write('"');
        }
        for (int i = 0; i < value.length(); i++) {
            char c = value.charAt(i);
            if (c == '"') {
                writer.write('"');
            }
            writer.write(c);
        }
        if (quote) {
            writer.write('"');
        }
    }
}
