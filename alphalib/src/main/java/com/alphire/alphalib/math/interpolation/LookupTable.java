package com.alphire.alphalib.math.interpolation;

import java.util.Collections;
import java.util.Map;
import java.util.TreeMap;

/**
 * Nearest-neighbor lookup table mapping calibrated {@code (input, output)} pairs.
 *
 * <p>Calling {@link #interpolate(double)} (or {@link #get(double)}) always returns
 * the exact output from the closest stored input key — it never creates a new
 * value between entries. Ties break toward the lower input key.
 *
 * <pre>{@code
 * LookupTable table = new LookupTable()
 *     .add(20.0, 2200.0)
 *     .add(40.0, 3100.0)
 *     .add(60.0, 3900.0);
 *
 * double rpm = table.interpolate(46.0); // returns 3100.0 (closest key is 40.0)
 * }</pre>
 */
public class LookupTable implements Interpolator {

    private final TreeMap<Double, Double> table = new TreeMap<>();

    /**
     * Adds or replaces a calibrated {@code (input, output)} entry.
     * Non-finite inputs or outputs are ignored so bad data cannot poison the table.
     *
     * @param input  input key
     * @param output exact output associated with {@code input}
     * @return {@code this} for fluent chaining
     */
    public LookupTable add(double input, double output) {
        if (Double.isFinite(input) && Double.isFinite(output)) {
            table.put(input, output);
        }
        return this;
    }

    /**
     * Alias for {@link #add(double, double)}.
     *
     * @param input  input key
     * @param output exact output associated with {@code input}
     * @return {@code this} for fluent chaining
     */
    public LookupTable put(double input, double output) {
        return add(input, output);
    }

    @Override
    public double interpolate(double input) {
        return interpolate(input, 0.0);
    }

    @Override
    public double interpolate(double input, double fallback) {
        double safeFallback = Double.isFinite(fallback) ? fallback : 0.0;
        if (table.isEmpty() || !Double.isFinite(input)) {
            return safeFallback;
        }

        Double exact = table.get(input);
        if (exact != null) {
            return exact;
        }

        Map.Entry<Double, Double> lower = table.floorEntry(input);
        Map.Entry<Double, Double> upper = table.ceilingEntry(input);

        if (lower == null) {
            return upper.getValue();
        }
        if (upper == null) {
            return lower.getValue();
        }

        double distLower = input - lower.getKey();
        double distUpper = upper.getKey() - input;
        return distLower <= distUpper ? lower.getValue() : upper.getValue();
    }

    /**
     * Removes the entry for {@code input}, if present.
     *
     * @param input key to remove
     * @return removed output, or {@code null} if not present
     */
    public Double remove(double input) {
        return table.remove(input);
    }

    /**
     * Removes all entries from this table.
     */
    public void clear() {
        table.clear();
    }

    /**
     * Returns the number of entries in this table.
     */
    public int size() {
        return table.size();
    }

    /**
     * Returns {@code true} if this table contains no entries.
     */
    public boolean isEmpty() {
        return table.isEmpty();
    }

    /**
     * Returns the smallest input key, or {@code Double.NaN} if empty.
     */
    public double minInput() {
        return table.isEmpty() ? Double.NaN : table.firstKey();
    }

    /**
     * Returns the largest input key, or {@code Double.NaN} if empty.
     */
    public double maxInput() {
        return table.isEmpty() ? Double.NaN : table.lastKey();
    }

    /**
     * Returns an unmodifiable sorted view of all stored {@code (input, output)} pairs.
     */
    public Map<Double, Double> getPoints() {
        return Collections.unmodifiableMap(table);
    }
}
