package org.team100.lib.camera;

import java.util.List;

import org.team100.lib.localization.map.FieldTag100;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

/**
 * Simulation of the common real-world situation where somebody is holding a
 * single tag up to a camera, expecting the robot to localize to it. This has
 * worked for several years, because the localizer is essentially 2d, so holding
 * the tag at the wrong height and orientation still produces roughly the same
 * 2d pose. The constant-landmark localizer finds out-of-place tags confusing;
 * the SLAM localizer should do better.
 */
public class HandheldTag {

    public Iterable<FieldTag100> get() {
        // tag in an arbitrary location.
        // this will be looked up in the map, which will yield a different location.
        return List.of(
                new FieldTag100(8, new Pose3d(3, 5, 0.5, new Rotation3d(0, 0, 1))));
    }
}
