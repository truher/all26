package org.team100.lib.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Offset;
import org.team100.lib.testing.TestUtil;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

class PoseEstimationHelperTest {
    private static final boolean DEBUG = false;
    private static final double DELTA = 0.01;

    @Test
    void testTransform() {
        Pose3d a = new Pose3d(0, 0, 0, new Rotation3d(0, 0, Math.PI));
        Pose3d b = new Pose3d(0, 0, 0, new Rotation3d(0, 0, Math.PI));
        Transform3d aToB = new Transform3d(a, b);
        if (DEBUG) {
            System.out.println(aToB.getTranslation());
            System.out.println(aToB.getRotation().toMatrix());
        }
        TestUtil.verify(new Transform3d(), aToB);
    }

    @Test
    void testGetRobotPoseInFieldCoords2() {
        // trivial example: if camera offset happens to match the camera global pose
        // then of course the robot global pose is the origin.
        Transform3d robotToCamera = new Transform3d(
                new Translation3d(1, 1, 1), Offset.FIXR);
        // tag facing back at the camera
        Pose3d tagInField = new Pose3d(2, 1, 1, new Rotation3d(0, 0, Math.PI));
        // tag on (z) bore, 1m away, facing the camera.
        Transform3d tagInCamera = new Transform3d(new Translation3d(0, 0, 1), Offset.TAG);
        // since the tag is on the bore, the camera is 1m away in x
        Pose3d fieldToCamera = PoseEstimationHelper.cameraInField(tagInField, tagInCamera);
        if (DEBUG) {
            System.out.println(fieldToCamera.getTranslation());
            System.out.println(fieldToCamera.getRotation().toMatrix());
        } // camera location with z pointing at world +x
        TestUtil.verify(new Pose3d(1, 1, 1, Rotation3d.ZERO).transformBy(Offset.FIX), fieldToCamera);
        Transform3d cameraToRobot = robotToCamera.inverse();
        if (DEBUG) {
            System.out.println(cameraToRobot);
        }
        Pose3d robotInField = PoseEstimationHelper.robotInField(fieldToCamera, robotToCamera);
        TestUtil.verify(new Pose3d(), robotInField);
    }

    @Test
    void testGetRobotPoseInFieldCoords3() {
        Transform3d cameraInRobot = new Transform3d(
                new Translation3d(1, 1, 1), Offset.FIXR);
        Pose3d tagInField = new Pose3d(2, 1, 1, new Rotation3d(0, 0, Math.PI));
        Transform3d tagInCamera = new Transform3d(new Translation3d(0, 0, 1), Offset.TAG);
        Pose3d cameraInField = PoseEstimationHelper.cameraInField(tagInField, tagInCamera);
        Pose3d robotInField = PoseEstimationHelper.robotInField(cameraInField, cameraInRobot);
        TestUtil.verify(new Pose3d(), robotInField);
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
