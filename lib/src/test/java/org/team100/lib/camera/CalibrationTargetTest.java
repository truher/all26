package org.team100.lib.camera;

import java.util.Arrays;

import org.junit.jupiter.api.Test;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.testing.TestUtil;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

public class CalibrationTargetTest {
    private static final boolean DEBUG = false;
    private static final Pose3d ORIGIN = new Pose3d(0, 0, 0, new Rotation3d(0, 0, Math.PI));

    /**
     * The tag array starts at the lower left, scans to the right,
     * then up, in the YZ plane.
     */
    @Test
    void testCenters() {
        // spacing is 0.0635*1.25 = 0.0793
        TestUtil.verify(new Translation3d(0, 0, 0),
                CalibrationTarget.center(ORIGIN, 100).getTranslation());
        TestUtil.verify(new Translation3d(0, -0.079, 0),
                CalibrationTarget.center(ORIGIN, 101).getTranslation());
        TestUtil.verify(new Translation3d(0, 0, 0.079),
                CalibrationTarget.center(ORIGIN, 110).getTranslation());
        for (int i = 0; i < 100; ++i) {
            Pose3d c = CalibrationTarget.center(ORIGIN, i);
            if (DEBUG)
                System.out.printf("%3d %6.3f %6.3f %6.3f\n", i, c.getX(), c.getY(), c.getZ());
        }
    }

    @Test
    void testAll1() {
        CalibrationTarget target = new CalibrationTarget(ORIGIN, 1);
        for (FieldTag100 tag : target.all()) {
            if (DEBUG)
                System.out.println(Arrays.toString(tag.corners()));
        }
    }

    @Test
    void testAll2() {
        CalibrationTarget target = new CalibrationTarget(
                new Pose3d(0, 1, 1, new Rotation3d(0, 0, -Math.PI / 2)), 1);
        for (FieldTag100 tag : target.all()) {
            if (DEBUG)
                System.out.println(tag);
        }
    }
}
