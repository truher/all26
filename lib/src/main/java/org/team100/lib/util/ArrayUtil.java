package org.team100.lib.util;

import java.util.StringJoiner;

public class ArrayUtil {
    public static double[] toDouble(float[] f) {
        double[] d = new double[f.length];
        for (int i = 0; i < f.length; ++i) {
            d[i] = f[i];
        }
        return d;
    }

    public static float[] toFloat(double[] d) {
        float[] f = new float[d.length];
        for (int i = 0; i < d.length; ++i) {
            f[i] = (float) d[i];
        }
        return f;
    }

    public static double[] times(double a, double[] x) {
        double[] y = new double[x.length];
        for (int i = 0; i < x.length; ++i) {
            y[i] = a * x[i];
        }
        return y;
    }

    public static String toString(double[] x) {
        StringJoiner j = new StringJoiner(", ", "[ ", " ]");
        for (double xx : x) {
            j.add(StrUtil.toStr(xx));
        }
        return j.toString();
    }

}
