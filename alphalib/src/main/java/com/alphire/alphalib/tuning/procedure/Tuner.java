package com.alphire.alphalib.tuning.procedure;

import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;

/**
 * Marks a {@code public static} zero-argument factory method returning a {@link TunerProcedure}
 * so AlphaTune automatically discovers and registers it at Robot Controller startup.
 *
 * <pre>{@code
 * @Tuner
 * public static TunerProcedure mecanumTuner() {
 *     return new MecanumTuner(Constants.drivetrainConfig);
 * }
 * }</pre>
 */
@Retention(RetentionPolicy.RUNTIME)
@Target(ElementType.METHOD)
public @interface Tuner {

    /**
     * Optional display name override shown in the AlphaTune web interface.
     * When empty, {@link TunerProcedure#getDisplayName()} is used.
     *
     * @return custom display name, or empty string for default
     */
    String name() default "";
}
