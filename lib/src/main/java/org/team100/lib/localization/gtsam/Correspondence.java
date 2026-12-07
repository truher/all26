package org.team100.lib.localization.gtsam;

import org.team100.lib.camera.Distortion;
import org.team100.lib.camera.Intrinsic;
import org.team100.lib.localization.map.FieldTag100;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * For a single tag, describes the correspondence between the four tag corners
 * as 3d world-relative landmarks and four 2d camera-pixel measurements, with
 * some camera parameters.
 */
public class Correspondence {
    public final double timestampSec;
    public final FieldTag100 tag;
    public final Translation3d[] landmarks;
    public final Translation2d[] measurements;
    public final Transform3d offset;
    public final Intrinsic intrinsic;
    public final Distortion distortion;

    /**
     * @param timestamp    seconds
     * @param tag
     * @param landmarks    in world coordinates
     * @param measurements (u,v) camera coordinates (u-right, v-down)
     * @param offset       from robot (x-fwd) to camera (z-bore x-right)
     * @param intrinsic
     * @param distortion
     */
    public Correspondence(
            double timestamp,
            FieldTag100 tag,
            Translation3d[] landmarks,
            Translation2d[] measurements,
            Transform3d offset,
            Intrinsic intrinsic,
            Distortion distortion) {
        if (landmarks.length != 4)
            throw new IllegalArgumentException();
        if (measurements.length != 4)
            throw new IllegalArgumentException();
        this.timestampSec = timestamp;
        this.tag = tag;
        this.landmarks = landmarks;
        this.measurements = measurements;
        this.offset = offset;
        this.intrinsic = intrinsic;
        this.distortion = distortion;
    }

}
