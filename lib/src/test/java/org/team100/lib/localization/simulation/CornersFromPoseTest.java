package org.team100.lib.localization.simulation;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertNull;

import java.util.Arrays;

import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Offset;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.testing.TestUtil;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

public class CornersFromPoseTest {
    private static final boolean DEBUG = false;

    @Test
    void testProj1() {
        // tag facing the camera
        Transform3d tagInCamera = new Transform3d(0, 0, 1, Offset.TAG);
        FieldTag100 tag = new FieldTag100(0, Pose3d.ZERO.transformBy(tagInCamera));
        Translation3d c0 = tag.corners()[0];
        if (DEBUG)
            System.out.println(c0);
        // the tag extent here is perpendicular to the bore.
        TestUtil.verify(new Translation3d(-0.082, 0.082, 1), c0);
    }

    @Test
    void testProj2() {
        // tag rotated to the left
        Transform3d tagInCamera = new Transform3d(0, 0, 1,
                new Rotation3d(0, 0, Math.PI / 4).rotateBy(Offset.TAG));
        FieldTag100 tag = new FieldTag100(0, Pose3d.ZERO.transformBy(tagInCamera));
        Translation3d c0 = tag.corners()[0];
        if (DEBUG)
            System.out.println(c0);
        // the lower-left corner is a bit less to the left and a bit closer
        TestUtil.verify(new Translation3d(-0.058, 0.082, 0.942), c0);
    }

    @Test
    void test0() {
        Camera camera = Camera.SIM0;
        // zero noise for test.
        CornersFromPose c = new CornersFromPose(() -> 0.0);
        // for now fake the camera pose
        Transform3d tagPose = new Transform3d(0, 0, 1,
                new Rotation3d(0, 0, -1).rotateBy(Offset.TAG));
        Pose3d cameraPose = new Pose3d().plus(Offset.get(camera).offset());
        FieldTag100 tag = new FieldTag100(0, new Pose3d().plus(Offset.get(camera).offset()).plus(tagPose));
        double[] pts = c.corners(camera, cameraPose, tag);
        if (DEBUG)
            System.out.println(Arrays.toString(pts));
        assertArrayEquals(new double[] {
                511, 622,
                594, 632,
                594, 467,
                511, 477 }, pts, 1.0);
        double[] ctr = c.center(camera, cameraPose, tag);
        assertArrayEquals(new double[] { 550, 550 }, ctr, 1.0);
    }

    @Test
    void test0a() {
        // sim0 k is (935,935,0,550,550)
        Camera camera = Camera.SIM0;
        // zero noise for test.
        CornersFromPose c = new CornersFromPose(() -> 0.0);
        double[] pts = c.corners(
                camera,
                new Pose3d(),
                new FieldTag100(0, new Pose3d(0.6, 0, 1, new Rotation3d(0, 0, 0))));
        // tag is not fully in view
        assertNull(pts);
    }

    @Test
    void test1() {
        double h = FieldTag100.FIELD_TAG_SIZE_M / 2;
        // tag in camera is rotated a bit.
        // note the names for the rotation arguments are wrong. these
        // are the rotation components around the x, y, and z axes,
        // but in this case those axes are not in the usual wpi orientation.
        // so rotating around y is "yaw"
        Transform3d tag = new Transform3d(0, 0, 1, new Rotation3d(0, 1, 0));
        Transform3d corner0 = new Transform3d(-h, h, 0, Rotation3d.ZERO);
        Transform3d corner1 = new Transform3d(h, h, 0, Rotation3d.ZERO);
        Transform3d corner2 = new Transform3d(h, -h, 0, Rotation3d.ZERO);
        Transform3d corner3 = new Transform3d(-h, -h, 0, Rotation3d.ZERO);
        Transform3d c0 = tag.plus(corner0);
        Transform3d c1 = tag.plus(corner1);
        Transform3d c2 = tag.plus(corner2);
        Transform3d c3 = tag.plus(corner3);
        TestUtil.verify(new Transform3d(-0.045, 0.083, 1.069, new Rotation3d(0, 1, 0)), c0);
        TestUtil.verify(new Transform3d(0.045, 0.083, 0.931, new Rotation3d(0, 1, 0)), c1);
        TestUtil.verify(new Transform3d(0.045, -0.083, 0.931, new Rotation3d(0, 1, 0)), c2);
        TestUtil.verify(new Transform3d(-0.045, -0.083, 1.069, new Rotation3d(0, 1, 0)), c3);

    }
}
