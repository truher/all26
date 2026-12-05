package org.team100.lib.localization.gtsam;

import org.team100.lib.camera.Distortion;
import org.team100.lib.camera.Intrinsic;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Describes the correspondence between a 3d world-relative landmark and a 2d
 * camera-pixel measurement.
 */
public class Correspondence {
    public final double timestamp;
    public final Translation3d landmark;
    public final Translation2d measurement;
    public final Transform3d offset;
    public final Intrinsic intrinsic;
    public final Distortion distortion;

    /**
     * @param timestamp   seconds
     * @param landmark    in world coordinates
     * @param measurement (u,v) camera coordinates (u-right, v-down)
     * @param offset      from robot (x-fwd) to camera (z-bore x-right)
     * @param intrinsic
     * @param distortion
     */
    public Correspondence(
            double timestamp,
            Translation3d landmark,
            Translation2d measurement,
            Transform3d offset,
            Intrinsic intrinsic,
            Distortion distortion) {
        this.timestamp = timestamp;
        this.landmark = landmark;
        this.measurement = measurement;
        this.offset = offset;
        this.intrinsic = intrinsic;
        this.distortion = distortion;
    }

}
