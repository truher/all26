package org.team100.lib.camera;

/**
 * Complete camera calibration using 4 intrinsic parameters, skew, and 4
 * Brown-Conrady distortion parameters, following the GTSAM Cal3DS2 calibration.
 */
public record Calibration(
        double fx, double fy, double s,
        double u0, double v0,
        double k1, double k2,
        double p1, double p2) {
}
