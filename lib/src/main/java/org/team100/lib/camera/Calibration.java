package org.team100.lib.camera;

import org.team100.lib.util.StrUtil;

/**
 * Complete camera calibration using 4 intrinsic parameters, skew, and 4
 * Brown-Conrady distortion parameters, following the GTSAM Cal3DS2 calibration.
 */
public record Calibration(
        double fx, double fy, double s,
        double u0, double v0,
        double k1, double k2,
        double p1, double p2) {

    @Override
    public String toString() {
        return "Calibration [ "
                + "fx=" + StrUtil.toStr(fx)
                + ", fy=" + StrUtil.toStr(fy)
                + ", s=" + StrUtil.toStr(s)
                + ", u0=" + StrUtil.toStr(u0)
                + ", v0=" + StrUtil.toStr(v0)
                + ", k1=" + StrUtil.toStr(k1)
                + ", k2=" + StrUtil.toStr(k2)
                + ", p1=" + StrUtil.toStr(p1)
                + ", p2=" + StrUtil.toStr(p2)
                + " ]";
    }

}
