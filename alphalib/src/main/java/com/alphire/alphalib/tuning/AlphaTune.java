package com.alphire.alphalib.tuning;

import android.content.Context;

import com.alphire.alphalib.tuning.procedure.TunerContext;
import com.alphire.alphalib.tuning.procedure.TunerProcedure;
import com.alphire.alphalib.tuning.procedure.TunerRegistry;
import com.alphire.alphalib.tuning.server.AlphaTuneServer;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.ftccommon.external.OnCreate;
import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.ftccommon.external.OnDestroy;
import org.firstinspires.ftc.robotcore.internal.opmode.ClassManager;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;

import java.io.IOException;
import java.util.List;

/**
 * Central AlphaTune coordinator and FTC Robot Controller lifecycle entry point.
 *
 * <p>Automatically starts the embedded web dashboard on port {@value #DEFAULT_PORT}
 * ({@code http://192.168.43.1:26456}), registers the {@code AlphaTune} OpMode, discovers
 * user {@link com.alphire.alphalib.tuning.procedure.Tuner}-annotated procedures, and manages
 * safe actuator execution.
 */
public class AlphaTune {

    /** Default HTTP port for the AlphaTune web dashboard. */
    public static final int DEFAULT_PORT = 26456;
    /** Registered Driver Station name for the AlphaTune OpMode. */
    public static final String OPMODE_NAME = "AlphaTune";
    /** Registered Driver Station group for the AlphaTune OpMode. */
    public static final String OPMODE_GROUP = "AlphaLib";

    private static final AlphaTune INSTANCE = new AlphaTune();

    private final TunerRegistry registry;
    private final TunerContext context;
    private final Object stateLock = new Object();

    private AlphaTuneServer server;
    private int port = DEFAULT_PORT;
    private String activeProcedureId;
    private OpModeManagerImpl opModeManager;
    private OpModeManagerNotifier.Notifications opModeListener;
    private boolean classFilterRegistered;
    private volatile boolean autoStartPending;

    /**
     * Returns the shared Robot Controller {@link AlphaTune} instance.
     *
     * @return singleton instance
     */
    public static AlphaTune getInstance() {
        return INSTANCE;
    }

    /**
     * Creates an {@link AlphaTune} controller backed by the default built-in {@link TunerRegistry}.
     */
    public AlphaTune() {
        this(new TunerRegistry(), new TunerContext());
    }

    /**
     * Creates an {@link AlphaTune} controller with a custom registry (useful for testing).
     *
     * @param registry procedure registry
     */
    public AlphaTune(TunerRegistry registry) {
        this(registry, new TunerContext());
    }

    /**
     * Creates an {@link AlphaTune} controller with custom registry and context.
     *
     * @param registry procedure registry
     * @param context  execution context
     */
    public AlphaTune(TunerRegistry registry, TunerContext context) {
        this.registry = registry;
        this.context = context;
        List<TunerProcedure> initial = registry.getAll();
        if (!initial.isEmpty()) {
            this.activeProcedureId = initial.get(0).getId();
        }
    }

    /**
     * FTC Robot Controller startup hook: registers {@code @Tuner} discovery and starts port 26456.
     *
     * @param androidContext Robot Controller application context
     */
    @OnCreate
    public static void onCreate(Context androidContext) {
        AlphaTune tune = getInstance();
        tune.registerClassFilterOnce();
        tune.startServerSafe(DEFAULT_PORT);
    }

    /**
     * FTC event loop hook: attaches {@link OpModeManagerImpl} so the web UI can start/stop AlphaTune.
     *
     * @param androidContext Robot Controller application context
     * @param eventLoop      active FTC event loop
     */
    @OnCreateEventLoop
    public static void onCreateEventLoop(Context androidContext, FtcEventLoop eventLoop) {
        if (eventLoop == null) {
            return;
        }
        getInstance().attachOpModeManager(eventLoop.getOpModeManager());
    }

    /**
     * FTC OpMode registrar hook: exposes {@link AlphaTuneOpMode} on the Driver Station.
     *
     * @param manager FTC OpMode manager
     */
    @OpModeRegistrar
    public static void registerOpModes(OpModeManager manager) {
        if (manager == null) {
            return;
        }
        OpModeMeta meta = new OpModeMeta.Builder()
                .setName(OPMODE_NAME)
                .setGroup(OPMODE_GROUP)
                .setFlavor(OpModeMeta.Flavor.TELEOP)
                .setDescription("AlphaTune interactive web tuner (port " + DEFAULT_PORT + ")")
                .build();
        manager.register(meta, AlphaTuneOpMode.class);
    }

    /**
     * FTC Robot Controller shutdown hook: stops all actuators and shuts down the HTTP server.
     *
     * @param androidContext Robot Controller application context
     */
    @OnDestroy
    public static void onDestroy(Context androidContext) {
        AlphaTune tune = getInstance();
        tune.emergencyStop();
        tune.detachOpModeManager();
        tune.stopServer();
    }

    /**
     * Returns this controller's procedure registry.
     *
     * @return tuner registry
     */
    public TunerRegistry getRegistry() {
        return registry;
    }

    /**
     * Returns this controller's execution context.
     *
     * @return tuner context
     */
    public TunerContext getContext() {
        return context;
    }

    /**
     * Starts the embedded HTTP server on the given port (restarting if already running).
     *
     * @param requestedPort TCP port ({@code 0} picks an ephemeral port)
     * @throws IOException if binding fails
     */
    public synchronized void startServer(int requestedPort) throws IOException {
        stopServer();
        AlphaTuneServer next = new AlphaTuneServer(requestedPort, this);
        next.startDaemon();
        this.server = next;
        int listening = next.getListeningPort();
        this.port = listening > 0 ? listening : requestedPort;
        context.log("AlphaTune server listening on port " + this.port);
    }

    /**
     * Starts the embedded HTTP server without throwing, logging any startup failure.
     *
     * @param requestedPort TCP port
     */
    public synchronized void startServerSafe(int requestedPort) {
        try {
            if (!isServerRunning()) {
                startServer(requestedPort);
            }
        } catch (IOException e) {
            context.log("Failed to start AlphaTune server on port " + requestedPort + ": " + e.getMessage());
        }
    }

    /**
     * Stops the embedded HTTP server if running.
     */
    public synchronized void stopServer() {
        if (server != null) {
            server.stop();
            server = null;
        }
    }

    /**
     * Returns whether the embedded HTTP server is currently running.
     *
     * @return {@code true} if alive
     */
    public synchronized boolean isServerRunning() {
        return server != null && server.isAlive();
    }

    /**
     * Returns the listening TCP port (or {@link #DEFAULT_PORT} before start).
     *
     * @return listening port
     */
    public synchronized int getPort() {
        return port;
    }

    /**
     * Attaches the active {@link HardwareMap} from {@link AlphaTuneOpMode} or tests.
     *
     * @param hardwareMap active hardware map
     * @param running     {@code true} when OpMode is started
     */
    public void attachHardware(HardwareMap hardwareMap, boolean running) {
        context.attachHardware(hardwareMap, running);
        context.log(running ? "AlphaTune OpMode started (hardware ready)" : "AlphaTune OpMode initialized");
    }

    /**
     * Detaches the active {@link HardwareMap} and immediately stops any active procedure test.
     */
    public void detachHardware() {
        synchronized (stateLock) {
            TunerProcedure active = getActiveProcedureLocked();
            if (active != null) {
                active.stop(context);
            }
            context.detachHardware();
        }
        autoStartPending = false;
        context.log("AlphaTune OpMode stopped");
    }

    /**
     * Invoked from {@link AlphaTuneOpMode#init_loop()} to complete web-initiated OpMode starts
     * once the FTC SDK finishes initializing hardware.
     */
    public void onOpModeInitLoop() {
        if (!autoStartPending) {
            return;
        }
        OpModeManagerImpl manager;
        synchronized (stateLock) {
            if (!autoStartPending || opModeManager == null) {
                return;
            }
            autoStartPending = false;
            manager = opModeManager;
        }
        manager.startActiveOpMode();
        context.log("Auto-started OpMode '" + OPMODE_NAME + "' after initialization");
    }

    /**
     * Invoked periodically from {@link AlphaTuneOpMode#loop()} to enforce safety watchdogs.
     */
    public void onOpModeLoop() {
        synchronized (stateLock) {
            TunerProcedure active = getActiveProcedureLocked();
            if (active != null) {
                active.loop(context);
            }
        }
    }

    /**
     * Immediately stops all active motor outputs on the current procedure.
     */
    public void emergencyStop() {
        synchronized (stateLock) {
            for (TunerProcedure proc : registry.getAll()) {
                try {
                    proc.stop(context);
                } catch (RuntimeException ignored) {
                    // Ensure all procedures attempt to stop.
                }
            }
        }
        context.log("Emergency stop triggered");
    }

    /**
     * Requests the FTC {@link OpModeManagerImpl} to initialize and start {@link AlphaTuneOpMode}.
     *
     * @throws IllegalStateException if no {@link OpModeManagerImpl} is attached yet
     */
    public void startTuningOpMode() {
        OpModeManagerImpl manager;
        synchronized (stateLock) {
            manager = this.opModeManager;
        }
        if (manager == null) {
            throw new IllegalStateException(
                    "OpModeManager is not attached. Start the AlphaTune OpMode from the Driver Station.");
        }
        if (context.getHardwareMap() != null && !context.isOpModeRunning()) {
            autoStartPending = false;
            manager.startActiveOpMode();
            context.log("Requested start of already-initialized OpMode '" + OPMODE_NAME + "' from web UI");
        } else {
            autoStartPending = true;
            manager.initOpMode(OPMODE_NAME);
            context.log("Requested init + auto-start of OpMode '" + OPMODE_NAME + "' from web UI");
        }
    }

    /**
     * Requests the FTC {@link OpModeManagerImpl} to stop the active OpMode and zeroes motors.
     */
    public void stopTuningOpMode() {
        autoStartPending = false;
        emergencyStop();
        OpModeManagerImpl manager;
        synchronized (stateLock) {
            manager = this.opModeManager;
        }
        if (manager != null) {
            manager.stopActiveOpMode();
            context.log("Requested stop of active OpMode from web UI");
        }
    }

    /**
     * Builds the dashboard status JSON served at {@code GET /api/status}.
     *
     * @return status JSON object
     */
    public JsonObject getStatusJson() {
        JsonObject status = new JsonObject();
        status.addProperty("port", getPort());
        status.addProperty("opModeName", OPMODE_NAME);
        status.addProperty("opModeGroup", OPMODE_GROUP);
        status.addProperty("opModeRunning", context.isOpModeRunning());
        status.addProperty("hardwareReady", context.isHardwareReady());
        synchronized (stateLock) {
            status.addProperty("activeProcedureId", activeProcedureId != null ? activeProcedureId : "");
            status.addProperty("canControlOpMode", opModeManager != null);
        }

        JsonArray motorsArr = new JsonArray();
        for (String name : context.getAvailableMotorNames()) {
            motorsArr.add(name);
        }
        status.add("availableMotors", motorsArr);

        JsonArray crServosArr = new JsonArray();
        for (String name : context.getAvailableCrServoNames()) {
            crServosArr.add(name);
        }
        status.add("availableCrServos", crServosArr);

        JsonArray analogArr = new JsonArray();
        for (String name : context.getAvailableAnalogInputNames()) {
            analogArr.add(name);
        }
        status.add("availableAnalogInputs", analogArr);

        status.addProperty("batteryVoltage", context.getBatteryVoltage());

        JsonArray procsArr = new JsonArray();
        for (TunerProcedure proc : registry.getAll()) {
            JsonObject p = new JsonObject();
            p.addProperty("id", proc.getId());
            p.addProperty("displayName", proc.getDisplayName());
            p.addProperty("category", proc.getCategory());
            p.addProperty("description", proc.getDescription());
            procsArr.add(p);
        }
        status.add("procedures", procsArr);

        JsonArray logsArr = new JsonArray();
        for (String entry : context.getLogs()) {
            logsArr.add(entry);
        }
        status.add("logs", logsArr);
        return status;
    }

    /**
     * Selects the requested procedure (stopping the previously active one if different) and
     * returns its current state JSON.
     *
     * @param id procedure ID
     * @return state JSON, or {@code null} if unknown ID
     */
    public JsonObject getProcedureState(String id) {
        synchronized (stateLock) {
            TunerProcedure target = registry.get(id);
            if (target == null) {
                return null;
            }
            if (activeProcedureId != null && !activeProcedureId.equals(id)) {
                TunerProcedure prev = registry.get(activeProcedureId);
                if (prev != null) {
                    prev.stop(context);
                }
            }
            activeProcedureId = id;
            return target.getState(context);
        }
    }

    /**
     * Executes an action on the given procedure and returns its updated state JSON.
     *
     * @param id      procedure ID
     * @param action  action name
     * @param payload action payload JSON
     * @return updated state JSON, or {@code null} if unknown ID
     */
    public JsonObject handleAction(String id, String action, JsonObject payload) {
        synchronized (stateLock) {
            TunerProcedure target = registry.get(id);
            if (target == null) {
                return null;
            }
            if (activeProcedureId != null && !activeProcedureId.equals(id)) {
                TunerProcedure prev = registry.get(activeProcedureId);
                if (prev != null) {
                    prev.stop(context);
                }
            }
            activeProcedureId = id;
            return target.handleAction(action, payload, context);
        }
    }

    private void registerClassFilterOnce() {
        synchronized (stateLock) {
            if (classFilterRegistered) {
                return;
            }
            classFilterRegistered = true;
        }
        try {
            ClassManager.getInstance().registerFilter(registry.createClassFilter());
        } catch (Throwable ignored) {
            // Avoid failing RC startup if ClassManager is unavailable in tests.
        }
    }

    private void attachOpModeManager(OpModeManagerImpl manager) {
        synchronized (stateLock) {
            if (this.opModeManager == manager) {
                return;
            }
            detachOpModeManagerLocked();
            this.opModeManager = manager;
            if (manager != null) {
                this.opModeListener = new OpModeManagerNotifier.Notifications() {
                    @Override
                    public void onOpModePreInit(OpMode opMode) {
                    }

                    @Override
                    public void onOpModePreStart(OpMode opMode) {
                    }

                    @Override
                    public void onOpModePostStop(OpMode opMode) {
                        emergencyStop();
                    }
                };
                manager.registerListener(this.opModeListener);
            }
        }
    }

    private void detachOpModeManager() {
        synchronized (stateLock) {
            detachOpModeManagerLocked();
        }
    }

    private void detachOpModeManagerLocked() {
        if (opModeManager != null && opModeListener != null) {
            try {
                opModeManager.unregisterListener(opModeListener);
            } catch (RuntimeException ignored) {
                // Ignore during shutdown.
            }
        }
        opModeManager = null;
        opModeListener = null;
    }

    private TunerProcedure getActiveProcedureLocked() {
        return activeProcedureId != null ? registry.get(activeProcedureId) : null;
    }
}
