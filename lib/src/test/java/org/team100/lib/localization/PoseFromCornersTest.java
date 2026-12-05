package org.team100.lib.localization;

import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Offset;
import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.testing.TestUtil;
import org.team100.lib.util.ArrayUtil;
import org.wpilib.math.geometry.Transform3d;

public class PoseFromCornersTest {
    private static final boolean DEBUG = false;

    @Test
    void test0() {
        PoseFromCorners estimator = new PoseFromCorners();
        // camera center is (550,550)
        Camera camera = Camera.SIM0;
        // tag squarely in front of the camera
        double[] corners = { 500, 600, 600, 600, 600, 500, 500, 500 };
        Transform3d pose = estimator.pose(camera, 1, corners);
        if (DEBUG)
            System.out.println(pose.getRotation().toMatrix());
        // pose is in the center, on the bore, and rotated.
        TestUtil.verify(new Transform3d(0, 0, 1.543, Offset.TAG), pose);
    }

    @Test
    void test1() {
        PoseFromCorners estimator = new PoseFromCorners();
        // camera center is (550,550)
        Camera camera = Camera.SIM0;
        double[] center = { 550, 550 };
        // tag squarely in front of the camera
        double[] corners = { 500, 600, 600, 600, 600, 500, 500, 500 };
        BlipWithCorners blip = new BlipWithCorners(
                0, 0, ArrayUtil.toFloat(center), ArrayUtil.toFloat(corners), null);
        Transform3d pose = estimator.pose(camera, blip);
        if (DEBUG)
            System.out.println(pose.getRotation().toMatrix());
        // pose is in the center, on the bore, and rotated.
        TestUtil.verify(new Transform3d(0, 0, 1.543, Offset.TAG), pose);
    }

}
