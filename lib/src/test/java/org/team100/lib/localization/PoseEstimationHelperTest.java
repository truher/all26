package org.team100.lib.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

class PoseEstimationHelperTest {
    private static final boolean DEBUG = false;
    private static final double DELTA = 0.01;

    @Test
    void testGetRobotPoseInFieldCoords2() {
        // trivial example: if camera offset happens to match the camera global pose
        // then of course the robot global pose is the origin.
        Transform3d cameraInRobot = new Transform3d(
                new Translation3d(1, 1, 1),
                new Rotation3d(0, 0, 0));
        Pose3d tagInField = new Pose3d(2, 1, 1, new Rotation3d(0, 0, 0));
        Transform3d tagInCamera = new Transform3d(new Translation3d(1, 0, 0), new Rotation3d());
        Pose3d cameraInField = PoseEstimationHelper.cameraInField(tagInField, tagInCamera);
        Pose3d robotInField = PoseEstimationHelper.robotInField(
                cameraInField,
                cameraInRobot);

        assertEquals(0, robotInField.getX(), DELTA);
        assertEquals(0, robotInField.getY(), DELTA);
        assertEquals(0, robotInField.getZ(), DELTA);
        assertEquals(0, robotInField.getRotation().getX(), DELTA);
        assertEquals(0, robotInField.getRotation().getY(), DELTA);
        assertEquals(0, robotInField.getRotation().getZ(), DELTA);
    }

    @Test
    void testGetRobotPoseInFieldCoords3() {
        Transform3d cameraInRobot = new Transform3d(
                new Translation3d(1, 1, 1),
                new Rotation3d(0, 0, 0));
        Pose3d tagInField = new Pose3d(2, 1, 1, new Rotation3d(0, 0, 0));
        Translation3d tagTranslationInCamera = new Translation3d(1, 0, 0);
        Rotation3d tagRotationInCamera = new Rotation3d(0, 0, 0);
        Transform3d tagInCamera = new Transform3d(
                tagTranslationInCamera,
                tagRotationInCamera);
        Pose3d cameraInField = PoseEstimationHelper.cameraInField(tagInField, tagInCamera);
        Pose3d robotInField = PoseEstimationHelper.robotInField(cameraInField, cameraInRobot);
        assertEquals(0, robotInField.getX(), DELTA);
        assertEquals(0, robotInField.getY(), DELTA);
        assertEquals(0, robotInField.getZ(), DELTA);
        assertEquals(0, robotInField.getRotation().getX(), DELTA);
        assertEquals(0, robotInField.getRotation().getY(), DELTA);
        assertEquals(0, robotInField.getRotation().getZ(), DELTA);
    }

    @Test
    void testCameraRotationInFieldCoords() {
        Transform3d cameraInRobot = new Transform3d(
                new Translation3d(0.5, 0, 0.5), // front camera
                new Rotation3d(0, -Math.PI / 4, Math.PI / 4)); // pi/4 tilt up, pi/4 yaw left
        // robot rotation should only ever be yaw
        Rotation3d robotRotationInFieldCoordsFromGyro = new Rotation3d(0, 0, Math.PI / 2);
        Rotation3d cameraRotationInField = PoseEstimationHelper.cameraRotationInField(
                cameraInRobot,
                robotRotationInFieldCoordsFromGyro);
        assertEquals(0, cameraRotationInField.getX(), DELTA); // still no roll
        assertEquals(-Math.PI / 4, cameraRotationInField.getY(), DELTA); // same tilt
        assertEquals(3 * Math.PI / 4, cameraRotationInField.getZ(), DELTA);
    }

    /**
     * We don't trust the camera's estimate of tag rotation. Instead, since we know
     * the pose of the tag, and we know the rotation of the camera (from the
     * gyro/compass and the camera offset), we calculate what the tag rotation
     * *should* be.
     */
    @Test
    void testtagRotationInRobotCoordsFromGyro() {
        {
            Rotation3d tagRotationInField = new Rotation3d(0, 0, 0); // on the far wall
            Rotation3d cameraRotationInField = new Rotation3d(0, 0, Math.PI / 4); // 45 degrees left
            Rotation3d tagRotationInCamera = PoseEstimationHelper.tagRotationInCamera(
                    tagRotationInField,
                    cameraRotationInField);
            assertEquals(0, tagRotationInCamera.getX(), DELTA);
            assertEquals(0, tagRotationInCamera.getY(), DELTA);
            assertEquals(-Math.PI / 4, tagRotationInCamera.getZ(), DELTA); // 45 degrees right
        }
        {
            Rotation3d tagRotationInField = new Rotation3d(0, 0, 0); // on the far wall
            Rotation3d cameraRotationInField = new Rotation3d(0, -Math.PI / 4, 0); // 45 degrees up
            Rotation3d tagRotationInCamera = PoseEstimationHelper.tagRotationInCamera(
                    tagRotationInField,
                    cameraRotationInField);
            assertEquals(0, tagRotationInCamera.getX(), DELTA);
            assertEquals(Math.PI / 4, tagRotationInCamera.getY(), DELTA); // 45 degrees down
            assertEquals(0, tagRotationInCamera.getZ(), DELTA);
        }
        {
            Rotation3d tagRotationInField = new Rotation3d(0, 0, 0); // on the far wall
            Rotation3d cameraRotationInField = new Rotation3d(0, -Math.PI / 4, Math.PI / 4); // pan/tilt
            Rotation3d tagRotationInCamera = PoseEstimationHelper.tagRotationInCamera(
                    tagRotationInField,
                    cameraRotationInField);
            // composing and then inverting multiple rotations yields this:
            assertEquals(-0.615, tagRotationInCamera.getX(), DELTA);
            assertEquals(0.523, tagRotationInCamera.getY(), DELTA);
            assertEquals(-0.955, tagRotationInCamera.getZ(), DELTA);
        }
    }

    @Test
    void testToFieldCoordinates() {
        {
            // opposite corner of 1,1 square
            Transform3d tagInCameraCords = new Transform3d(
                    new Translation3d(Math.sqrt(2), 0, 0),
                    new Rotation3d(0, 0, -Math.PI / 4));
            Pose3d tagInFieldCords = new Pose3d(
                    new Translation3d(1, 1, 0),
                    new Rotation3d());
            Pose3d cameraInField = PoseEstimationHelper.cameraInField(tagInFieldCords, tagInCameraCords);
            assertEquals(0, cameraInField.getX(), DELTA);
            assertEquals(0, cameraInField.getY(), DELTA);
            assertEquals(0, cameraInField.getZ(), DELTA);
            assertEquals(0, cameraInField.getRotation().getX(), DELTA);
            assertEquals(0, cameraInField.getRotation().getY(), DELTA);
            assertEquals(Math.PI / 4, cameraInField.getRotation().getZ(), DELTA); // pan45
        }
        {
            // in front, high
            Transform3d tagInCameraCords = new Transform3d(
                    new Translation3d(Math.sqrt(2), 0, 0),
                    new Rotation3d(0, Math.PI / 4, 0));
            Pose3d tagInFieldCords = new Pose3d(
                    new Translation3d(1, 0, 1),
                    new Rotation3d());
            Pose3d cameraInField = PoseEstimationHelper.cameraInField(tagInFieldCords, tagInCameraCords);
            assertEquals(0, cameraInField.getX(), DELTA);
            assertEquals(0, cameraInField.getY(), DELTA);
            assertEquals(0, cameraInField.getZ(), DELTA);
            assertEquals(0, cameraInField.getRotation().getX(), DELTA);
            assertEquals(-Math.PI / 4, cameraInField.getRotation().getY(), DELTA); // tilt45
            assertEquals(0, cameraInField.getRotation().getZ(), DELTA);
        }
    }

    @Test
    void testApplyCameraOffset() {
        // trivial example: if camera offset happens to match the camera global pose
        // then of course the robot global pose is the origin.
        Pose3d cameraInField = new Pose3d(
                new Translation3d(1, 1, 1),
                new Rotation3d(0, 0, 0));
        Transform3d cameraInRobot = new Transform3d(
                new Translation3d(1, 1, 1),
                new Rotation3d(0, 0, 0));
        Pose3d robotInField = PoseEstimationHelper.robotInField(cameraInField, cameraInRobot);
        assertEquals(0, robotInField.getX(), DELTA);
        assertEquals(0, robotInField.getY(), DELTA);
        assertEquals(0, robotInField.getZ(), DELTA);
        assertEquals(0, robotInField.getRotation().getX(), DELTA);
        assertEquals(0, robotInField.getRotation().getY(), DELTA);
        assertEquals(0, robotInField.getRotation().getZ(), DELTA);
    }

}
