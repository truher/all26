package org.team100.lib.camera;

import org.team100.lib.uncertainty.VariableR1;

/**
 * @param cal   expected value
 * @param sigma standard deviations, fx, fy, s, u0, v0, k1, k2, p1, p2
 */
public record NoisyCalibration(Calibration cal, double[] sigma) {
    public VariableR1 fx() {
        return VariableR1.fromStdDev(cal.fx(), sigma[0]);
    }

    public VariableR1 fy() {
        return VariableR1.fromStdDev(cal.fy(), sigma[1]);
    }

    public VariableR1 s() {
        return VariableR1.fromStdDev(cal.s(), sigma[2]);
    }

    public VariableR1 u0() {
        return VariableR1.fromStdDev(cal.u0(), sigma[3]);
    }

    public VariableR1 v0() {
        return VariableR1.fromStdDev(cal.v0(), sigma[4]);
    }

    public VariableR1 k1() {
        return VariableR1.fromStdDev(cal.k1(), sigma[5]);
    }

    public VariableR1 k2() {
        return VariableR1.fromStdDev(cal.k2(), sigma[6]);
    }

    public VariableR1 p1() {
        return VariableR1.fromStdDev(cal.p1(), sigma[7]);
    }

    public VariableR1 p2() {
        return VariableR1.fromStdDev(cal.p2(), sigma[8]);
    }

}
