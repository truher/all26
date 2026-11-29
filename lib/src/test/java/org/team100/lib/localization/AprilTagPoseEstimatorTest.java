package org.team100.lib.localization;

import org.junit.jupiter.api.Test;
import org.team100.lib.testing.TestUtil;
import org.wpilib.math.geometry.CoordinateSystem;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.util.Nat;
import org.wpilib.vision.apriltag.AprilTagPoseEstimator;

public class AprilTagPoseEstimatorTest {
    private static final boolean DEBUG = false;

    /** Remind myself what the WPI code does. */
    @Test
    void test0() {
        AprilTagPoseEstimator.Config conf = new AprilTagPoseEstimator.Config(
                0.1635, 935, 935, 550, 550);
        AprilTagPoseEstimator estimator = new AprilTagPoseEstimator(conf);
        // corners in the middle
        double[] corners = new double[] { 500, 600, 600, 600, 600, 500, 500, 500 };
        double[] homography = PoseFromCorners.getOpenCvHomographyArray(corners);
        Transform3d est = estimator.estimate(homography, corners);
        // the wpi apriltag thing returns a pose in z-forward, like the
        // camera really does, and with the positive normal into the page.
        TestUtil.verify(new Transform3d(0, 0, 1.529, Rotation3d.ZERO), est);
    }

    /** Figure out how change of basis works. */
    @Test
    void test1() {
        CoordinateSystem cam = CoordinateSystem.EDN();
        CoordinateSystem field = CoordinateSystem.NWU();
        Transform3d incam = new Transform3d(0, 0, 1, new Rotation3d(0, 1, 0));
        Transform3d asfield = CoordinateSystem.convert(incam, cam, field);
        TestUtil.verify(new Transform3d(1, 0, 0, new Rotation3d(0, 0, -1)), asfield);
    }

    /** Figure out how change of basis works. */
    @Test
    void test2() {
        CoordinateSystem cam = CoordinateSystem.EDN();
        CoordinateSystem field = CoordinateSystem.NWU();
        Transform3d incam = new Transform3d(0, 0, 1, new Rotation3d(0, Math.PI, 0));
        Transform3d asfield = CoordinateSystem.convert(incam, cam, field);
        TestUtil.verify(new Transform3d(1, 0, 0, new Rotation3d(0, 0, Math.PI)), asfield);
    }

    @Test
    void test3() {
        Transform3d raw = new Transform3d(0, 0, 1, Rotation3d.ZERO);
        Transform3d FIX_NORMAL = new Transform3d(
                0, 0, 0, new Rotation3d(
                        MatBuilder.fill(Nat.N3(), Nat.N3(),
                                0, -1, 0, //
                                0, 0, -1, //
                                1, 0, 0)));
        if (DEBUG)
            System.out.println(raw.plus(FIX_NORMAL));
        FIX_NORMAL = new Transform3d(
                0, 0, 0, new Rotation3d(0, Math.PI, 0)).plus(
                        new Transform3d(0, 0, 0, new Rotation3d(
                                MatBuilder.fill(Nat.N3(), Nat.N3(),
                                        0, -1, 0, //
                                        0, 0, -1, //
                                        1, 0, 0))));
        if (DEBUG)
            System.out.println(FIX_NORMAL.getRotation().toMatrix());
        Rotation3d fix = new Rotation3d(-Math.PI / 2, 0, -Math.PI / 2);
        if (DEBUG)
            System.out.println(fix.toMatrix());

    }

}
