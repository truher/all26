package org.team100.lib.targeting;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Offset;
import org.team100.lib.targeting.network.Target;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;

class TestCameraAngles {
    private static final double DELTA = 0.001;

    @Test
    void testCameraAngles1() {
        // camera down 30
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.toRadians(30), 0)).plus(Offset.FIX);
        // sight on-bore
        Target sight = new Target(0, new Rotation3d(), 1);
        Translation2d t = TargetLocalizer.sightToRobotRelative(camera, sight).get();
        // 30-60-90 triangle, so sqrt(3) in x
        assertEquals(1.732, t.getX(), DELTA);
        assertEquals(0, t.getY(), DELTA);
    }

    @Test
    void testCameraAngles2() {
        // camera down 30
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.toRadians(30), 0)).plus(Offset.FIX);
        // sight 25 down, 10 right
        Target sight = new Target(0, new Rotation3d(Math.toRadians(-25), Math.toRadians(10), 0), 1);
        Translation2d t = TargetLocalizer.sightToRobotRelative(camera, sight).get();
        // steeper than 45 down
        assertEquals(0.691, t.getX(), DELTA);
        // a bit to the right
        assertEquals(-0.194, t.getY(), DELTA);
    }

    @Test
    void testCameraAngles3() {
        // camera down 45
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.toRadians(45), 0)).plus(Offset.FIX);
        // sight on bore
        Target sight = new Target(0, new Rotation3d(), 1);
        Translation2d t = TargetLocalizer.sightToRobotRelative(camera, sight).get();
        // 45 down means distance = height
        assertEquals(1, t.getX(), DELTA);
        assertEquals(0, t.getY(), DELTA);
    }

    @Test
    void testCameraAngles4() {
        // camera offset in all axes, down 30
        Transform3d camera = new Transform3d(1, 1, 1, new Rotation3d(0, Math.toRadians(30), 0)).plus(Offset.FIX);
        // sight on bore
        Target sight = new Target(0, new Rotation3d(), 1);
        Transform3d t = TargetLocalizer.sightInRobotCoords(camera, sight);
        // offset, sqrt(3) + 1
        // offset should be the same.
        assertEquals(1, t.getX(), DELTA);
        assertEquals(1, t.getY(), DELTA);
        assertEquals(1, t.getZ(), DELTA);
        assertEquals(0, t.getRotation().getX(), DELTA);
        assertEquals(0.523, t.getRotation().getY(), DELTA);
        assertEquals(0, t.getRotation().getZ(), DELTA);
    }

    @Test
    void testCameraAngles5() {
        // camera offset in all axes, down 30
        Transform3d camera = new Transform3d(1, 1, 1, new Rotation3d(0, Math.toRadians(30), 0)).plus(Offset.FIX);
        // sight on bore
        Target sight = new Target(0, new Rotation3d(), 1);
        Translation2d t = TargetLocalizer.sightToRobotRelative(camera, sight).get();
        // offset, sqrt(3) + 1
        assertEquals(2.732, t.getX(), DELTA);
        assertEquals(1, t.getY(), DELTA);
    }

    @Test
    void testCameraAngles6() {
        // down 45, yaw 180
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.toRadians(45), Math.PI)).plus(Offset.FIX);
        // sight on bore
        Target sight = new Target(0, new Rotation3d(), 1);
        Translation2d t = TargetLocalizer.sightToRobotRelative(camera, sight).get();
        // facing back
        assertEquals(-1, t.getX(), DELTA);
        assertEquals(0, t.getY(), DELTA);
    }

    @Test
    void testCameraAngles7() {
        // down 45, left 90
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.toRadians(45), Math.PI / 2))
                .plus(Offset.FIX);
        Target sight = new Target(0, new Rotation3d(), 1);
        Translation2d t = TargetLocalizer.sightToRobotRelative(camera, sight).get();
        // facing left
        assertEquals(0, t.getX(), DELTA);
        assertEquals(1, t.getY(), DELTA);
    }

    @Test
    void testCameraAngles8() {
        // roll inverted, down 45
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(Math.PI, Math.toRadians(45), 0)).plus(Offset.FIX);
        // sight is 45 to the left
        Target sight = new Target(0, new Rotation3d(0, Math.toRadians(-45), 0), 1);
        Translation2d t = TargetLocalizer.sightToRobotRelative(camera, sight).get();
        // camera still pointing at x=1
        assertEquals(1, t.getX(), DELTA);
        // left sight is to the right due to inversion
        assertEquals(-1.414, t.getY(), DELTA);
    }

    @Test
    void testCameraAngles9() {
        // camera down 45
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(0, Math.toRadians(45), 0)).plus(Offset.FIX);
        // sight is 45 to the left
        Target sight = new Target(0, new Rotation3d(0, Math.toRadians(-45), 0), 1);
        Translation2d t = TargetLocalizer.sightToRobotRelative(camera, sight).get();
        // camera still pointing at x=1
        assertEquals(1, t.getX(), DELTA);
        // distance to the floor is sqrt(2), so y sight at 45 is the same
        assertEquals(1.414, t.getY(), DELTA);
    }

    @Test
    void testCameraAngles10() {
        // roll 90 right, down 45
        Transform3d camera = new Transform3d(0, 0, 1, new Rotation3d(Math.PI / 2, Math.toRadians(45), 0))
                .plus(Offset.FIX);
        // sight is down 45
        Target sight = new Target(0, new Rotation3d(Math.toRadians(-45), 0, 0), 1);
        Translation2d t = TargetLocalizer.sightToRobotRelative(camera, sight).get();
        // this was wrong before; roll to the right and look "down" -- you're looking to
        // the left.
        // assertEquals(-1, t.getY(), DELTA);
        assertEquals(1, t.getX(), DELTA);
        assertEquals(1.414, t.getY(), DELTA);
    }
}