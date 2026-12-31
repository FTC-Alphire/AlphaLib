package com.alphire.alphalib.tuning.procedure;

import com.alphire.alphalib.tuning.controller.ControllerTuner;
import com.alphire.alphalib.tuning.controller.ControllerType;
import com.alphire.alphalib.tuning.drivetrain.HDriveTuner;
import com.alphire.alphalib.tuning.drivetrain.MecanumTuner;
import com.alphire.alphalib.tuning.drivetrain.TankTuner;
import com.google.gson.JsonObject;

import org.firstinspires.ftc.robotcore.internal.opmode.ClassFilter;

import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;

/**
 * Thread-safe registry of {@link TunerProcedure} instances, pre-populated with built-in
 * drivetrain tuners and supporting automatic {@link Tuner}-annotated method discovery.
 */
public class TunerRegistry {

    private final Map<String, TunerProcedure> procedures = new LinkedHashMap<>();

    /**
     * Creates a registry pre-populated with the built-in Mecanum, H-Drive, and Tank tuners.
     */
    public TunerRegistry() {
        this(true);
    }

    /**
     * Creates a registry, optionally pre-populating built-in drivetrain tuners.
     *
     * @param registerBuiltIns {@code true} to register built-in drivetrain tuners
     */
    public TunerRegistry(boolean registerBuiltIns) {
        if (registerBuiltIns) {
            register(new MecanumTuner());
            register(new HDriveTuner());
            register(new TankTuner());
            register(new ControllerTuner(ControllerType.ALPHA_HYBRID));
            register(new ControllerTuner(ControllerType.PID));
            register(new ControllerTuner(ControllerType.FEEDFORWARD));
            register(new ControllerTuner(ControllerType.BANG_BANG));
        }
    }

    /**
     * Registers a procedure by its {@link TunerProcedure#getId()}.
     * If a procedure with the same ID already exists, it is replaced so user {@link Tuner}
     * methods can supply pre-configured defaults (for example existing {@code Constants}).
     *
     * @param procedure procedure to register
     */
    public synchronized void register(TunerProcedure procedure) {
        Objects.requireNonNull(procedure, "procedure must not be null");
        String id = Objects.requireNonNull(procedure.getId(), "procedure id must not be null");
        if (id.trim().isEmpty()) {
            throw new IllegalArgumentException("procedure id must not be blank");
        }
        procedures.put(id, procedure);
    }

    /**
     * Looks up a registered procedure by ID.
     *
     * @param id procedure identifier
     * @return matching procedure, or {@code null} if not registered
     */
    public synchronized TunerProcedure get(String id) {
        if (id == null) {
            return null;
        }
        return procedures.get(id);
    }

    /**
     * Returns whether a procedure with the given ID is registered.
     *
     * @param id procedure identifier
     * @return {@code true} if present
     */
    public synchronized boolean contains(String id) {
        return id != null && procedures.containsKey(id);
    }

    /**
     * Returns an unmodifiable snapshot of all registered procedures in insertion order.
     *
     * @return registered procedures
     */
    public synchronized List<TunerProcedure> getAll() {
        return Collections.unmodifiableList(new ArrayList<>(procedures.values()));
    }

    /**
     * Scans a class for valid {@code public static} zero-argument methods annotated with
     * {@link Tuner} that return a {@link TunerProcedure}, registering each discovered instance.
     *
     * @param clazz class to inspect
     */
    public void scanClass(Class<?> clazz) {
        if (clazz == null) {
            return;
        }
        Method[] methods;
        try {
            methods = clazz.getDeclaredMethods();
        } catch (Throwable ignored) {
            return;
        }
        for (Method method : methods) {
            Tuner annotation = method.getAnnotation(Tuner.class);
            if (annotation == null) {
                continue;
            }
            int modifiers = method.getModifiers();
            if (!Modifier.isStatic(modifiers) || !Modifier.isPublic(modifiers)) {
                continue;
            }
            if (method.getParameterTypes().length != 0) {
                continue;
            }
            if (!TunerProcedure.class.isAssignableFrom(method.getReturnType())) {
                continue;
            }
            try {
                Object result = method.invoke(null);
                if (result instanceof TunerProcedure) {
                    TunerProcedure procedure = (TunerProcedure) result;
                    String overrideName = annotation.name();
                    if (overrideName != null && !overrideName.trim().isEmpty()) {
                        procedure = new NamedProcedureWrapper(procedure, overrideName.trim());
                    }
                    register(procedure);
                }
            } catch (Throwable ignored) {
                // Never fail Robot Controller startup due to a broken user @Tuner method.
            }
        }
    }

    /**
     * Creates an FTC SDK {@link ClassFilter} that discovers {@link Tuner}-annotated methods
     * across both compiled app classes and OnBotJava classes.
     *
     * @return FTC {@link ClassFilter}
     */
    public ClassFilter createClassFilter() {
        return new ClassFilter() {
            @Override
            public void filterAllClassesStart() {
            }

            @Override
            public void filterOnBotJavaClassesStart() {
            }

            @Override
            public void filterExternalLibrariesClassesStart() {
            }

            @Override
            public void filterClass(Class clazz) {
                scanClass(clazz);
            }

            @Override
            public void filterOnBotJavaClass(Class clazz) {
                scanClass(clazz);
            }

            @Override
            public void filterExternalLibrariesClass(Class clazz) {
                scanClass(clazz);
            }

            @Override
            public void filterAllClassesComplete() {
            }

            @Override
            public void filterOnBotJavaClassesComplete() {
            }

            @Override
            public void filterExternalLibrariesClassesComplete() {
            }
        };
    }

    private static final class NamedProcedureWrapper implements TunerProcedure {
        private final TunerProcedure delegate;
        private final String displayName;

        NamedProcedureWrapper(TunerProcedure delegate, String displayName) {
            this.delegate = delegate;
            this.displayName = displayName;
        }

        @Override
        public String getId() {
            return delegate.getId();
        }

        @Override
        public String getDisplayName() {
            return displayName;
        }

        @Override
        public String getCategory() {
            return delegate.getCategory();
        }

        @Override
        public String getDescription() {
            return delegate.getDescription();
        }

        @Override
        public JsonObject getState(TunerContext context) {
            JsonObject state = delegate.getState(context);
            if (state != null) {
                state.addProperty("displayName", displayName);
            }
            return state;
        }

        @Override
        public JsonObject handleAction(String action, JsonObject payload, TunerContext context) {
            JsonObject state = delegate.handleAction(action, payload, context);
            if (state != null) {
                state.addProperty("displayName", displayName);
            }
            return state;
        }

        @Override
        public void loop(TunerContext context) {
            delegate.loop(context);
        }

        @Override
        public void stop(TunerContext context) {
            delegate.stop(context);
        }
    }
}
