package com.alphire.alphalib.drive.config;

/**
 * Mutable configuration property wrapper used by drivetrain config DSL classes.
 *
 * @param <T> property value type
 */
public final class ConfigValue<T> {

    private T value;
    private boolean explicitlySet;

    /**
     * Creates an unset configuration value initialized to {@code null}.
     */
    public ConfigValue() {
        this(null);
    }

    /**
     * Creates a configuration value initialized with the given default value.
     *
     * @param defaultValue initial default value (may be {@code null})
     */
    public ConfigValue(T defaultValue) {
        this.value = defaultValue;
        this.explicitlySet = false;
    }

    /**
     * Sets this configuration property to {@code value} and marks it as explicitly set.
     *
     * @param value new value (may be {@code null} to clear an optional setting)
     */
    public void set(T value) {
        this.value = value;
        this.explicitlySet = true;
    }

    /**
     * Returns the current value of this property (may be {@code null}).
     *
     * @return current value
     */
    public T get() {
        return value;
    }

    /**
     * Returns the current value if non-null, otherwise returns {@code fallback}.
     *
     * @param fallback fallback value when current value is {@code null}
     * @return current value or {@code fallback}
     */
    public T getOrDefault(T fallback) {
        return value != null ? value : fallback;
    }

    /**
     * Returns whether {@link #set(Object)} has been called on this property.
     *
     * @return {@code true} if explicitly set
     */
    public boolean isSet() {
        return explicitlySet;
    }

    /**
     * Returns whether the current value is non-null.
     *
     * @return {@code true} if non-null
     */
    public boolean isPresent() {
        return value != null;
    }
}
