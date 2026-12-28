package com.alphire.alphalib.tuning.procedure;

import com.google.gson.JsonObject;

/**
 * Contract for any tuning procedure hosted by AlphaTune (drivetrains, localizers, controllers, etc.).
 */
public interface TunerProcedure {

    /**
     * Returns the unique URL-safe identifier for this procedure (for example {@code "mecanum"}).
     *
     * @return unique procedure ID
     */
    String getId();

    /**
     * Returns the human-readable title shown in the AlphaTune dashboard.
     *
     * @return display name
     */
    String getDisplayName();

    /**
     * Returns the sidebar category grouping (for example {@code "Drivetrain"}).
     *
     * @return category name
     */
    String getCategory();

    /**
     * Returns a short description of what this procedure configures and verifies.
     *
     * @return procedure description
     */
    String getDescription();

    /**
     * Returns the current JSON state snapshot sent to the web UI.
     *
     * @param context current tuning execution context
     * @return JSON state object
     */
    JsonObject getState(TunerContext context);

    /**
     * Handles an interactive action sent from the web UI and returns the updated state JSON.
     *
     * @param action  action name
     * @param payload action parameters (may be {@code null} or empty)
     * @param context current tuning execution context
     * @return updated JSON state object
     */
    JsonObject handleAction(String action, JsonObject payload, TunerContext context);

    /**
     * Periodic update invoked from the tuning OpMode {@code loop()} (used for safety watchdogs).
     *
     * @param context current tuning execution context
     */
    void loop(TunerContext context);

    /**
     * Immediately stops all active actuators and clears transient test state.
     *
     * @param context current tuning execution context
     */
    void stop(TunerContext context);
}
