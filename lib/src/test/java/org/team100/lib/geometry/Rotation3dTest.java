package org.team100.lib.geometry;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

import org.junit.jupiter.api.Test;
import org.team100.lib.testing.TestUtil;
import org.team100.lib.util.StrUtil;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Nat;

public class Rotation3dTest {
    private static final boolean DEBUG = false;

    private Rotation3d lerp(Rotation3d a, Rotation3d b, double t) {
        Quaternion dq = b.getQuaternion().minus(a.getQuaternion()).log();
        return new Rotation3d(a.getQuaternion().plus(dq.times(t).exp()));
    }

    /**
     * The projection of Rotation3d into Rotation2d can be confusing, because it's
     * not a continuous function. If the pitch is not 90 degrees, then the
     * projection is the yaw. If the pitch is 90 degrees, then the projection is the
     * roll.
     */
    @Test
    void testProjection() {
        for (double i = 0; i < 3; i += 0.1) {
            Rotation3d a = new Rotation3d(1, i, 2);
            System.out.printf("%f %f\n", i, a.getZ());
        }
        Rotation3d a = new Rotation3d(1, Math.PI / 2, 2);
        System.out.printf("%f\n", a.getZ());
    }

    @Test
    void testQuaternion() {
        Rotation3d a = new Rotation3d(1, 0, 0);
        Rotation3d b = new Rotation3d(0, 1, 0);
        Rotation3d i = lerp(a, b, 1);
        assertEquals(b, i);
    }

    @Test
    void testInterpolation() {
        Rotation3d a = new Rotation3d(1, 0, 0);
        Rotation3d b = new Rotation3d(0, 1, 0);
        // see https://github.com/wpilibsuite/allwpilib/issues/8523
        assertEquals(b, a.interpolate(b, 1));
    }

    @Test
    void testInterpolation2() {
        Rotation3d a = new Rotation3d(1, 0, 0);
        Rotation3d b = new Rotation3d(0, 1, 0);
        Rotation3d d = b.rotateBy(a.inverse());
        // rotation is not commutative.
        // see https://github.com/wpilibsuite/allwpilib/issues/8523
        assertNotEquals(b, a.rotateBy(d));
    }

    @Test
    void testInterpolation3() {
        Rotation3d a = new Rotation3d(1, 0, 0);
        Rotation3d b = new Rotation3d(0, 1, 0);
        Rotation3d d = new Rotation3d(-1, 1, 0);
        assertEquals(b, a.rotateBy(d));
    }

    @Test
    void testInterpolation4() {
        Rotation3d a = new Rotation3d(1, 0, 0);
        Rotation3d b = new Rotation3d(0, 1, 0);
        Quaternion bq = b.getQuaternion();
        if (DEBUG)
            System.out.printf("b (%6.3f %6.3f %6.3f %6.3f)\n", bq.getW(), bq.getX(), bq.getY(), bq.getZ());
        Rotation3d i = a.interpolate(b, 1);
        Quaternion iq = i.getQuaternion();
        if (DEBUG)
            System.out.printf("i (%6.3f %6.3f %6.3f %6.3f)\n", iq.getW(), iq.getX(), iq.getY(), iq.getZ());
    }

    @Test
    void testMystery0() {
        Quaternion q = new Quaternion(0.5, 0.5, -0.5, 0.5);
        Rotation3d r = new Rotation3d(q);
        if (DEBUG)
            System.out.printf("R(%6.3f %6.3f %6.3f)\n", r.getX(), r.getY(), r.getZ());
    }

    @Test
    void testMystery1() {
        Matrix<N3, N3> R = MatBuilder.fill(Nat.N3(), Nat.N3(),
                1.1706E-6, 1.4934E-6, 1.0000E0, //
                -1.0000E0, 1.6759E-9, 1.1706E-6, //
                -1.6741E-9, -1.0000E0, 1.4934E-6);
        double norm = R.times(R.transpose()).minus(Matrix.eye(Nat.N3())).normF();
        assertEquals(0.0, norm, 1e-9);
        Rotation3d r = new Rotation3d(R);
        if (DEBUG)
            System.out.printf("R(%6.3f %6.3f %6.3f)\n", r.getX(), r.getY(), r.getZ());
    }

    @Test
    void testMystery2() {
        // these are almost the same
        Pose3d resultPose3d0 = new Pose3d(
                -1.544, -0.000, -0.000, new Rotation3d(-Math.PI / 2, 0.000, -Math.PI / 2));
        Pose3d resultPose3d1 = new Pose3d(
                -1.544, -0.000, -0.000, new Rotation3d(-1.571, 0.000, -1.571));
        Transform3d transform0 = new Transform3d(resultPose3d0, new Pose3d());
        Transform3d transform1 = new Transform3d(resultPose3d1, new Pose3d());
        // the euler angles are very different!
        if (DEBUG)
            System.out.printf("transform0 %s\n", StrUtil.toStr(transform0));
        if (DEBUG)
            System.out.printf("transform1 %s\n", StrUtil.toStr(transform1));
        // the euler angles are very different!
        assertEquals(0, transform0.getRotation().getX(), 1e-3);
        assertEquals(-1.571, transform0.getRotation().getY(), 1e-3);
        assertEquals(1.571, transform0.getRotation().getZ(), 1e-3);
        assertEquals(-2.356, transform1.getRotation().getX(), 1e-3);
        assertEquals(-1.571, transform1.getRotation().getY(), 1e-3);
        assertEquals(-2.356, transform1.getRotation().getZ(), 1e-3);
        if (DEBUG)
            System.out.printf("q0 %s\n", transform0.getRotation().getQuaternion());
        if (DEBUG)
            System.out.printf("q1 %s\n", transform1.getRotation().getQuaternion());
        // but these are "the same" rotation.
        TestUtil.verify(transform0, transform1);
    }

}
