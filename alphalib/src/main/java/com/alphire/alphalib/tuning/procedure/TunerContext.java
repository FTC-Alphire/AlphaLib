package com.alphire.alphalib.tuning.procedure;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.text.SimpleDateFormat;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Date;
import java.util.Deque;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;
import java.util.function.LongSupplier;

/**
 * Execution context passed to {@link TunerProcedure} instances, providing safe access to the
 * active {@link HardwareMap}, discovered motor names, bounded activity logs, and a clock source.
 */
public class TunerContext {

    private static final int MAX_LOG_ENTRIES = 60;

    private final LongSupplier clockNanos;
    private final Deque<String> logs = new ArrayDeque<>();
    private final Object lock = new Object();

    private volatile HardwareMap hardwareMap;
    private volatile boolean opModeRunning;

    /**
     * Creates a context backed by {@link System#nanoTime()}.
     */
    public TunerContext() {
        this(System::nanoTime);
    }

    /**
     * Creates a context with a custom nanosecond clock supplier (useful for deterministic tests).
     *
     * @param clockNanos monotonic nanosecond clock supplier
     */
    public TunerContext(LongSupplier clockNanos) {
        this.clockNanos = clockNanos != null ? clockNanos : System::nanoTime;
    }

    /**
     * Attaches or updates the active FTC {@link HardwareMap} and OpMode running flag.
     *
     * @param hardwareMap active hardware map (may be {@code null})
     * @param running     {@code true} while the tuning OpMode is actively running (started)
     */
    public void attachHardware(HardwareMap hardwareMap, boolean running) {
        synchronized (lock) {
            this.hardwareMap = hardwareMap;
            this.opModeRunning = running && hardwareMap != null;
        }
    }

    /**
     * Detaches the active {@link HardwareMap} and marks the OpMode as stopped.
     */
    public void detachHardware() {
        synchronized (lock) {
            this.hardwareMap = null;
            this.opModeRunning = false;
        }
    }

    /**
     * Returns the currently attached {@link HardwareMap}, or {@code null} if unavailable.
     *
     * @return active hardware map or {@code null}
     */
    public HardwareMap getHardwareMap() {
        return hardwareMap;
    }

    /**
     * Returns whether the tuning OpMode is actively running.
     *
     * @return {@code true} if started and running
     */
    public boolean isOpModeRunning() {
        return opModeRunning;
    }

    /**
     * Returns whether hardware commands may safely be sent ({@code hardwareMap != null} and running).
     *
     * @return {@code true} if hardware is ready for motor output
     */
    public boolean isHardwareReady() {
        return hardwareMap != null && opModeRunning;
    }

    /**
     * Returns a sorted, unmodifiable list of {@link DcMotorEx} / {@link DcMotor} names discovered
     * from the attached {@link HardwareMap}. Returns an empty list if no map is attached.
     *
     * @return sorted motor names
     */
    public List<String> getAvailableMotorNames() {
        HardwareMap map = this.hardwareMap;
        if (map == null) {
            return Collections.emptyList();
        }
        Set<String> names = new TreeSet<>();
        try {
            Set<String> exNames = map.getAllNames(DcMotorEx.class);
            if (exNames != null) {
                names.addAll(exNames);
            }
        } catch (RuntimeException ignored) {
            // Mocked or custom HardwareMap implementations may not implement getAllNames.
        }
        try {
            if (map.dcMotor != null) {
                for (Map.Entry<String, DcMotor> entry : map.dcMotor.entrySet()) {
                    if (entry.getKey() != null) {
                        names.add(entry.getKey());
                    }
                }
            }
        } catch (RuntimeException ignored) {
            // Ignore unavailable DeviceMapping in tests.
        }
        return Collections.unmodifiableList(new ArrayList<>(names));
    }

    /**
     * Appends a timestamped message to the bounded in-memory log buffer.
     *
     * @param message message text
     */
    public void log(String message) {
        if (message == null) {
            return;
        }
        String timestamp;
        synchronized (lock) {
            SimpleDateFormat fmt = new SimpleDateFormat("HH:mm:ss", Locale.US);
            timestamp = fmt.format(new Date());
            if (logs.size() >= MAX_LOG_ENTRIES) {
                logs.removeFirst();
            }
            logs.addLast("[" + timestamp + "] " + message);
        }
    }

    /**
     * Returns a snapshot of recent timestamped log messages (oldest first).
     *
     * @return unmodifiable list of log entries
     */
    public List<String> getLogs() {
        synchronized (lock) {
            return Collections.unmodifiableList(new ArrayList<>(logs));
        }
    }

    /**
     * Returns the current monotonic time in nanoseconds from this context's clock.
     *
     * @return timestamp in nanoseconds
     */
    public long nowNanos() {
        return clockNanos.getAsLong();
    }
}
