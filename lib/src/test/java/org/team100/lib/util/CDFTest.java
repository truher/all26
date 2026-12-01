package org.team100.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.Random;
import java.util.function.DoubleUnaryOperator;

import org.junit.jupiter.api.Test;

public class CDFTest {
    private static final boolean DEBUG = false;

    @Test
    void test0() {
        CDF cdf = new CDF();
        cdf.add(1);
        assertEquals(0, cdf.get(0), 1e-3);
        assertEquals(1.0, cdf.get(1), 1e-3);
    }

    @Test
    void test1() {
        CDF cdf = new CDF();
        for (double x = 0.1; x < 1; x += 0.1) {
            cdf.add(x);
        }
        assertEquals(0.5, cdf.get(0.5), 1e-3);
        assertEquals(1.0, cdf.get(1), 1e-3);
    }

    @Test
    void test2() {
        CDF cdf = new CDF();
        cdf.add(1);
        cdf.add(1);
        cdf.add(2);
        cdf.add(3);
        assertEquals(0, cdf.get(0), 1e-3);
        assertEquals(0.5, cdf.get(1), 1e-3);
        assertEquals(0.75, cdf.get(2), 1e-3);
        assertEquals(1, cdf.get(3), 1e-3);
    }

    @Test
    void testFn() {
        // the functional form of the CDF.
        CDF cdf = new CDF();
        Random rand = new Random();
        for (int i = 0; i < 100; ++i) {
            cdf.add(rand.nextGaussian());
        }
        DoubleUnaryOperator f = cdf.f();
        for (double x = -2; x < 2; x += 0.2) {
            if (DEBUG)
                System.out.printf("%f %f\n", x, f.applyAsDouble(x));
        }
    }

    @Test
    void testInv() {
        // the functional form of the inverse CDF.
        CDF cdf = new CDF();
        Random rand = new Random();
        for (int i = 0; i < 100; ++i) {
            cdf.add(rand.nextGaussian());
        }
        DoubleUnaryOperator f = cdf.inv();
        for (double x = 0; x <= 1.1; x += 0.05) {
            if (DEBUG)
                System.out.printf("%f %f\n", x, f.applyAsDouble(x));
        }
        if (DEBUG)
            System.out.printf("p95 %f\n", f.applyAsDouble(0.95));
    }

}
