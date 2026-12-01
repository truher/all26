package org.team100.lib.util;

import org.wpilib.math.util.MathUtil;

public record Tuple(double x, double y) {
    public static Tuple interpolate(Tuple a, Tuple b, double t) {
        return new Tuple(
                MathUtil.lerp(a.x, b.x, t),
                MathUtil.lerp(a.y, b.y, t));
    }
}