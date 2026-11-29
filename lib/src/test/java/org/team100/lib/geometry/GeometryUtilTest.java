package org.team100.lib.geometry;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.team100.lib.geometry.se2.AccelerationSE2;
import org.team100.lib.geometry.se2.VelocitySE2;
import org.team100.lib.testing.TestUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.util.Nat;

class GeometryUtilTest {
    private static final boolean DEBUG = false;

    private static final double DELTA = 0.001;

    @Test
    void testProject() {
        {
            ChassisVelocities prev = new ChassisVelocities(0.5, 0.5, 0);
            ChassisVelocities target = new ChassisVelocities(1, 0, 0);
            ChassisVelocities result = GeometryUtil.project(prev, target);
            assertEquals(0.5, result.vx, 1e-12);
            assertEquals(0, result.vy, 1e-12);
            assertEquals(0, result.omega, 1e-12);
            assertEquals(0, GeometryUtil.getCourse(result).get().getRadians(), 1e-12);
        }
        {
            ChassisVelocities prev = new ChassisVelocities(0.5, 0.5, 1);
            ChassisVelocities target = new ChassisVelocities(1, 0, 0);
            ChassisVelocities result = GeometryUtil.project(prev, target);
            assertEquals(0.5, result.vx, 1e-12);
            assertEquals(0, result.vy, 1e-12);
            assertEquals(1, result.omega, 1e-12);
            assertEquals(0, GeometryUtil.getCourse(result).get().getRadians(), 1e-12);
        }
        {
            ChassisVelocities prev = new ChassisVelocities(0.5, 0.5, 1);
            ChassisVelocities target = new ChassisVelocities(2, 0, 1);
            ChassisVelocities result = GeometryUtil.project(prev, target);
            assertEquals(0.5, result.vx, 1e-12);
            assertEquals(0, result.vy, 1e-12);
            assertEquals(1, result.omega, 1e-12);
            assertEquals(0, GeometryUtil.getCourse(result).get().getRadians(), 1e-12);
        }
        {
            ChassisVelocities prev = new ChassisVelocities(1, 0, 0);
            ChassisVelocities target = new ChassisVelocities(1, 0, 0);
            ChassisVelocities result = GeometryUtil.project(prev, target);
            assertEquals(1, result.vx, 1e-12);
            assertEquals(0, result.vy, 1e-12);
            assertEquals(0, result.omega, 1e-12);
            assertEquals(0, GeometryUtil.getCourse(result).get().getRadians(), 1e-12);
        }
        {
            // project onto itself, no-op.
            ChassisVelocities prev = new ChassisVelocities(1.99996732, -0.01143327, 3.50000000);
            ChassisVelocities target = new ChassisVelocities(1.99996732, -0.01143327, 3.50000000);
            assertEquals(-0.005716666136460627, GeometryUtil.getCourse(target).get().getRadians(), 1e-12);
            ChassisVelocities result = GeometryUtil.project(prev, target);
            assertEquals(1.99996732, result.vx, 1e-12);
            assertEquals(-0.01143327, result.vy, 1e-12);
            assertEquals(3.5, result.omega, 1e-12);
            assertEquals(-0.005716666136460627, GeometryUtil.getCourse(result).get().getRadians(), 1e-12);
        }
    }

    @Test
    void testSlog() {
        Twist2d twist = GeometryUtil.slog(
                new Pose2d(1, 0, Rotation2d.ZERO));
        assertEquals(1, twist.dx, DELTA);
        assertEquals(0, twist.dy, DELTA);
        assertEquals(0, twist.dtheta, DELTA);

        // this twist represents an arc that ends up at the endpoint.
        twist = GeometryUtil.slog(
                new Pose2d(1, 0, Rotation2d.CCW_PI_2));
        assertEquals(0.785, twist.dx, DELTA);
        assertEquals(-0.785, twist.dy, DELTA);
        assertEquals(1.571, twist.dtheta, DELTA);
    }

    @Test
    void testCollinear() {
        assertTrue(GeometryUtil.isColinear(
                new Pose2d(0, 0, new Rotation2d()),
                new Pose2d(1, 0, new Rotation2d())));
        assertFalse(GeometryUtil.isColinear(
                new Pose2d(0, 0, new Rotation2d()),
                new Pose2d(1, 0, new Rotation2d(Math.PI))));
        assertTrue(GeometryUtil.isColinear(
                new Pose2d(0, 0, new Rotation2d(Math.PI / 2)),
                new Pose2d(0, 1, new Rotation2d(Math.PI / 2))));
        assertFalse(GeometryUtil.isColinear(
                new Pose2d(),
                new Pose2d(1, 1, new Rotation2d())));
    }

    @Test
    void testParallel() {
        assertTrue(GeometryUtil.isParallel(new Rotation2d(), new Rotation2d()));
        assertTrue(GeometryUtil.isParallel(new Rotation2d(), new Rotation2d(Math.PI)));
    }

    @Test
    void testCameraOffset() {
        // make sure i understand how 3d transform composition works.
        // 1m to the left, tilted 45 degrees up.
        Transform3d xFwdOffset = new Transform3d(
                new Translation3d(0, 1, 0),
                new Rotation3d(0, -Math.PI / 4, 0));
        Transform3d toZForward = new Transform3d(
                Translation3d.ZERO,
                new Rotation3d(MatBuilder.fill(Nat.N3(), Nat.N3(), //
                        0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0)));
        Transform3d z0 = xFwdOffset.plus(toZForward);
        Rotation3d r = xFwdOffset.getRotation();
        if (DEBUG)
            System.out.printf("xfwd %f %f %f\n", r.getX(), r.getY(), r.getZ());
        Rotation3d rz = z0.getRotation();
        if (DEBUG)
            System.out.printf("z0 %f %f %f\n", rz.getX(), rz.getY(), rz.getZ());
        TestUtil.verify(new Rotation3d(-Math.PI / 4, 0, -Math.PI / 2), rz);
        // translation is unchanged
        TestUtil.verify(xFwdOffset.getTranslation(), z0.getTranslation());
    }

    @Test
    void testCompose0() {
        TestUtil.verify(
                new Pose2d(1, 0, Rotation2d.ZERO),
                GeometryUtil.compose(
                        new Pose2d(),
                        new Pose2d(1, 0, Rotation2d.ZERO)));
        TestUtil.verify(
                new Pose2d(2, 0, Rotation2d.ZERO),
                GeometryUtil.compose(
                        new Pose2d(1, 0, Rotation2d.ZERO),
                        new Pose2d(1, 0, Rotation2d.ZERO)));
        TestUtil.verify(
                new Pose2d(1, 1, Rotation2d.PI),
                GeometryUtil.compose(
                        new Pose2d(1, 0, Rotation2d.CCW_PI_2),
                        new Pose2d(1, 0, Rotation2d.CCW_PI_2)));
        TestUtil.verify(
                new Pose2d(0, 0, Rotation2d.ZERO),
                GeometryUtil.compose(
                        new Pose2d(1, 0, Rotation2d.CCW_PI_2),
                        new Pose2d(0, 1, Rotation2d.CW_PI_2)));
    }

    @Test
    void testEvolve() {
        // control interval is 1 second
        double dt = 1;
        // initially motionless
        Pose2d x0 = new Pose2d();
        VelocitySE2 v0 = new VelocitySE2(0, 0, 0);
        // target velocity is 1 m/s
        VelocitySE2 v1 = new VelocitySE2(1, 0, 0);
        // accel from 0 to 1 in 1 sec => accel is 1 m/s/s.
        AccelerationSE2 a = v1.accel(v0, dt);
        TestUtil.verify(new AccelerationSE2(1, 0, 0), a);
        // constant accel for 1 sec => x is 0.5 m.
        Pose2d x1 = GeometryUtil.evolve(x0, v0, a, dt);
        TestUtil.verify(new Pose2d(0.5, 0, Rotation2d.ZERO), x1);
    }
}
