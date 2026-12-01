package org.team100.lib.util;

import java.util.TreeMap;
import java.util.function.DoubleUnaryOperator;

import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;

/**
 * Cumulative Distribution Function
 */
public class CDF {
    private final TreeMap<Double, Long> f;
    double n = 0;

    public CDF() {
        f = new TreeMap<>();
    }

    public void add(double x) {
        f.merge(x, 1L, Long::sum);
        n++;
    }

    public double get(double x) {
        if (n == 0) {
            return 0.0;
        }
        long cumulativeCount = f.headMap(x, true).values().stream().reduce(Long::sum).orElse(0l);
        return (double) cumulativeCount / n;
    }

    /** The CDF as a function */
    public DoubleUnaryOperator f() {
        InterpolatingDoubleTreeMap map = new InterpolatingDoubleTreeMap();
        // make sure the left edge is zero.
        map.put(Math.nextDown(f.firstKey()), 0.0);
        for (double x : f.keySet()) {
            map.put(x, get(x));
        }
        return map::get;
    }

    /** The inverse CDF as a function */
    public DoubleUnaryOperator inv() {
        InterpolatingDoubleTreeMap map = new InterpolatingDoubleTreeMap();
        // in this case it's ok for the left edge to be constant
        for (double x : f.keySet()) {
            map.put(get(x), x);
        }
        return map::get;
    }
}
