package org.team100.lib.localization.gtsam;

import org.team100.lib.camera.Distortion;
import org.team100.lib.camera.Intrinsic;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * @param timestamp   seconds
 * @param landmark    in world coordinates
 * @param measurement (u,v) camera coordinates (u-right, v-down)
 * @param offset      from robot (x-fwd) to camera (z-bore x-right)
 * @param intrinsic
 * @param distortion
 */
public record Corners(
        double timestamp,
        Translation3d landmark,
        Translation2d measurement,
        Transform3d offset,
        Intrinsic intrinsic,
        Distortion distortion) {
}
