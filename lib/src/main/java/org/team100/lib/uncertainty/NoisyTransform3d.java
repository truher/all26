package org.team100.lib.uncertainty;

import org.wpilib.math.geometry.Transform3d;

/**
 * @param transform expected value
 * @param sigma     standard deviations, in order (x, y, z, rx, ry, rz)
 */
public record NoisyTransform3d(Transform3d transform, double[] sigma) {

    public VariableR1 x() {
        return VariableR1.fromStdDev(transform.getX(), sigma[0]);
    }

    public VariableR1 y() {
        return VariableR1.fromStdDev(transform.getY(), sigma[1]);
    }

    public VariableR1 z() {
        return VariableR1.fromStdDev(transform.getZ(), sigma[2]);
    }

    public VariableR1 rx() {
        return VariableR1.fromStdDev(transform.getRotation().getX(), sigma[3]);
    }

    public VariableR1 ry() {
        return VariableR1.fromStdDev(transform.getRotation().getY(), sigma[4]);
    }

    public VariableR1 rz() {
        return VariableR1.fromStdDev(transform.getRotation().getZ(), sigma[5]);
    }

}
