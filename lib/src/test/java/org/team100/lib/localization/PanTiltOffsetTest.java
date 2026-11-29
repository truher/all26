package org.team100.lib.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.team100.lib.testing.TestUtil;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Figure out how to correct for pan and tilt
 *
 * Same diagram as VisionTransformTest.
 *
 * Test case where the robot and the tag are at opposite corners of a square.
 * The robot is at the origin, which is at the lower right corner, facing the
 * opposite corner. The tag is at the upper left, visible from below. Tag
 * orientation "into the page" is up.
 * 
 * .*
 * .* facing up
 * .*
 * TAG................. (1, 0)
 * ....................
 * ....................
 * ....................
 * ....................
 * .............*......
 * ...............*.... facing the tag
 * .................*..
 * .................ROBOT (0,0)
 * (1,0)
 * 
 * tag pose is R(0)|t(1,1)
 * robot pose is R(pi/4)|t(0,0)
 */
class PanTiltOffsetTest {
    private static final double DELTA = 0.01;

    /**
     * Correct for offset but the offset is zero.
     */
    @Test
    void testZeroOffset() {
        Transform3d cameraInRobot = new Transform3d(
                new Translation3d(), new Rotation3d());

        // gyro input
        Rotation3d robotRotationInFieldCoordsFromGyro = new Rotation3d(0, 0, Math.PI / 4);

        // this is x-fwd, not camera z-fwd
        Rotation3d cameraRotationInField = cameraInRobot.getRotation()
                .rotateBy(robotRotationInFieldCoordsFromGyro);
        TestUtil.verify(new Rotation3d(0, 0, Math.PI / 4), cameraRotationInField);

        // camera input; we ignore the rotation from the camera.
        Translation3d tagTranslationInCamera = new Translation3d(Math.sqrt(2), 0, 0);

        // lookup the tag pose
        Pose3d tagInField = new Pose3d(1, 1, 0, new Rotation3d(0, 0, Math.PI));

        Rotation3d tagRotationInCamera = PoseEstimationHelper.tagRotationInCamera(
                tagInField.getRotation(), cameraRotationInField);
        TestUtil.verify(new Rotation3d(0, 0, 3 * Math.PI / 4), tagRotationInCamera);

        Transform3d tagInCamera = new Transform3d(
                tagTranslationInCamera, tagRotationInCamera);

        // apply the inverted camera transform to the tag to get the camera pose
        Pose3d cameraInField = PoseEstimationHelper.cameraInField(tagInField, tagInCamera);
        assertEquals(0, cameraInField.getTranslation().getX(), DELTA);
        assertEquals(0, cameraInField.getTranslation().getY(), DELTA);
        assertEquals(0, cameraInField.getTranslation().getZ(), DELTA);
        assertEquals(0, cameraInField.getRotation().getX(), DELTA);
        assertEquals(0, cameraInField.getRotation().getY(), DELTA);
        assertEquals(Math.PI / 4, cameraInField.getRotation().getZ(), DELTA);

        // now apply the camera offset to get the robot pose.
        Pose3d robotInField = cameraInField.transformBy(cameraInRobot.inverse());
        assertEquals(0, robotInField.getTranslation().getX(), DELTA);
        assertEquals(0, robotInField.getTranslation().getY(), DELTA);
        assertEquals(0, robotInField.getTranslation().getZ(), DELTA);
        assertEquals(0, robotInField.getRotation().getX(), DELTA);
        assertEquals(0, robotInField.getRotation().getY(), DELTA);
        assertEquals(Math.PI / 4, robotInField.getRotation().getZ(), DELTA);
    }

    /**
     * Dolly back 0.5m behind the robot center.
     */
    @Test
    void testDolly() {
        Transform3d cameraInRobot = new Transform3d(
                new Translation3d(-0.5, 0, 0),
                new Rotation3d());

        // gyro input
        Rotation3d robotRotationInFieldCoordsFromGyro = new Rotation3d(0, 0, Math.PI / 4);

        // we use the camera rotation to fix up the camera input
        // note the order here.
        Rotation3d cameraRotationInField = cameraInRobot.getRotation()
                .rotateBy(robotRotationInFieldCoordsFromGyro);

        // camera input; we ignore the rotation from the camera.
        // because the camera happens to be pointing at the tag, the distance is simply
        // longer by the amount of the offset
        Translation3d tagTranslationInCamera = new Translation3d(Math.sqrt(2) + 0.5, 0, 0);

        // lookup the tag pose
        Pose3d tagInFieldCoords = new Pose3d(1, 1, 0, new Rotation3d(0, 0, 0));

        // don't trust the camera-derived rotation, calculate it instead from the gyro
        Rotation3d tagRotationInCamera = PoseEstimationHelper.tagRotationInCamera(
                tagInFieldCoords.getRotation(),
                cameraRotationInField);

        // check that the derived tag rotation is correct
        assertEquals(-Math.PI / 4, tagRotationInCamera.getZ(), DELTA);

        // now we have the corrected camera view
        Transform3d tagInCamera = new Transform3d(
                tagTranslationInCamera,
                tagRotationInCamera);

        // apply the inverted camera transform to the tag to get the camera pose
        Pose3d cameraInField = PoseEstimationHelper.cameraInField(tagInFieldCoords, tagInCamera);
        assertEquals(-Math.sqrt(2) / 4, cameraInField.getTranslation().getX(), DELTA);
        assertEquals(-Math.sqrt(2) / 4, cameraInField.getTranslation().getY(), DELTA);
        assertEquals(0, cameraInField.getTranslation().getZ(), DELTA);
        assertEquals(0, cameraInField.getRotation().getX(), DELTA);
        assertEquals(0, cameraInField.getRotation().getY(), DELTA);
        assertEquals(Math.PI / 4, cameraInField.getRotation().getZ(), DELTA);

        // now apply the camera offset to get the robot pose.
        Pose3d robotInField = cameraInField.transformBy(cameraInRobot.inverse());
        assertEquals(0, robotInField.getTranslation().getX(), DELTA);
        assertEquals(0, robotInField.getTranslation().getY(), DELTA);
        assertEquals(0, robotInField.getTranslation().getZ(), DELTA);
        assertEquals(0, robotInField.getRotation().getX(), DELTA);
        assertEquals(0, robotInField.getRotation().getY(), DELTA);
        assertEquals(Math.PI / 4, robotInField.getRotation().getZ(), DELTA);
    }

    /**
     * Pan 45 degrees to the left.
     */
    @Test
    void testPan() {
        Transform3d cameraInRobot = new Transform3d(
                new Translation3d(),
                new Rotation3d(0, 0, Math.PI / 4));

        // gyro input
        Rotation3d robotRotationInFieldCoordsFromGyro = new Rotation3d(0, 0, Math.PI / 4);

        // we use the camera rotation to fix up the camera input
        // note the order here.
        Rotation3d cameraRotationInField = cameraInRobot.getRotation()
                .rotateBy(robotRotationInFieldCoordsFromGyro);

        // camera input; we ignore the rotation from the camera.
        // because of the pan, the translation is different.
        Translation3d tagTranslationInCamera = new Translation3d(1, -1, 0);

        // lookup the tag pose
        Pose3d tagInField = new Pose3d(1, 1, 0, new Rotation3d(0, 0, 0));

        // don't trust the camera-derived rotation, calculate it instead from the gyro
        Rotation3d tagRotationInCamera = PoseEstimationHelper.tagRotationInCamera(
                tagInField.getRotation(),
                cameraRotationInField);

        // check that the derived tag rotation is correct
        // because of the pan, the rotation is different.
        assertEquals(-Math.PI / 2, tagRotationInCamera.getZ(), DELTA);

        // now we have the corrected camera view
        Transform3d tagInCameraCoords = new Transform3d(
                tagTranslationInCamera,
                tagRotationInCamera);

        // apply the inverted camera transform to the tag to get the camera pose
        // should be at the origin but looking 90 degrees left
        Pose3d cameraInField = PoseEstimationHelper.cameraInField(tagInField, tagInCameraCoords);
        assertEquals(0, cameraInField.getTranslation().getX(), DELTA);
        assertEquals(0, cameraInField.getTranslation().getY(), DELTA);
        assertEquals(0, cameraInField.getTranslation().getZ(), DELTA);
        assertEquals(0, cameraInField.getRotation().getX(), DELTA);
        assertEquals(0, cameraInField.getRotation().getY(), DELTA);
        assertEquals(Math.PI / 2, cameraInField.getRotation().getZ(), DELTA);

        // now apply the camera offset to get the robot pose.
        Pose3d robotInField = cameraInField.transformBy(cameraInRobot.inverse());
        assertEquals(0, robotInField.getTranslation().getX(), DELTA);
        assertEquals(0, robotInField.getTranslation().getY(), DELTA);
        assertEquals(0, robotInField.getTranslation().getZ(), DELTA);
        assertEquals(0, robotInField.getRotation().getX(), DELTA);
        assertEquals(0, robotInField.getRotation().getY(), DELTA);
        assertEquals(Math.PI / 4, robotInField.getRotation().getZ(), DELTA);
    }

    /**
     * Truck sqrt(2)m left.
     */
    @Test
    void testTruck() {
        Transform3d cameraInRobot = new Transform3d(
                new Translation3d(0, Math.sqrt(2), 0),
                new Rotation3d(0, 0, 0));

        // gyro input
        Rotation3d robotRotationInFieldCoordsFromGyro = new Rotation3d(0, 0, Math.PI / 4);

        // we use the camera rotation to fix up the camera input
        // note the order here.
        Rotation3d cameraRotationInField = cameraInRobot.getRotation()
                .rotateBy(robotRotationInFieldCoordsFromGyro);

        // camera input; we ignore the rotation from the camera.
        // because of the truck, the translation is different.
        Translation3d tagTranslationInCamera = new Translation3d(Math.sqrt(2), -Math.sqrt(2), 0);

        // lookup the tag pose
        Pose3d tagInField = new Pose3d(1, 1, 0, new Rotation3d(0, 0, 0));

        // don't trust the camera-derived rotation, calculate it instead from the gyro
        Rotation3d tagRotationInCamera = PoseEstimationHelper.tagRotationInCamera(
                tagInField.getRotation(),
                cameraRotationInField);

        // check that the derived tag rotation is correct
        // because of the pan, the rotation is different.
        assertEquals(-Math.PI / 4, tagRotationInCamera.getZ(), DELTA);

        // now we have the corrected camera view
        Transform3d tagInCameraCoords = new Transform3d(
                tagTranslationInCamera,
                tagRotationInCamera);

        // apply the inverted camera transform to the tag to get the camera pose
        // should be moved to the left
        Pose3d cameraInField = PoseEstimationHelper.cameraInField(tagInField, tagInCameraCoords);
        assertEquals(-1, cameraInField.getTranslation().getX(), DELTA);
        assertEquals(1, cameraInField.getTranslation().getY(), DELTA);
        assertEquals(0, cameraInField.getTranslation().getZ(), DELTA);
        assertEquals(0, cameraInField.getRotation().getX(), DELTA);
        assertEquals(0, cameraInField.getRotation().getY(), DELTA);
        assertEquals(Math.PI / 4, cameraInField.getRotation().getZ(), DELTA);

        // now apply the camera offset to get the robot pose.
        Pose3d robotInField = cameraInField.transformBy(cameraInRobot.inverse());
        assertEquals(0, robotInField.getTranslation().getX(), DELTA);
        assertEquals(0, robotInField.getTranslation().getY(), DELTA);
        assertEquals(0, robotInField.getTranslation().getZ(), DELTA);
        assertEquals(0, robotInField.getRotation().getX(), DELTA);
        assertEquals(0, robotInField.getRotation().getY(), DELTA);
        assertEquals(Math.PI / 4, robotInField.getRotation().getZ(), DELTA);
    }

    /**
     * Moved and rotated, all in 2d.
     */
    @Test
    void testAll2d() {
        Transform3d cameraInRobotCoords = new Transform3d(
                new Translation3d(Math.sqrt(2), Math.sqrt(2), 0),
                new Rotation3d(0, 0, -Math.PI / 2));

        // gyro input
        Rotation3d robotRotationInFieldCoordsFromGyro = new Rotation3d(0, 0, Math.PI / 4);

        // we use the camera rotation to fix up the camera input
        // note the order here.
        Rotation3d cameraRotationInFieldCoords = cameraInRobotCoords.getRotation()
                .rotateBy(robotRotationInFieldCoordsFromGyro);

        // camera input; we ignore the rotation from the camera.
        // because of the truck, the translation is different.
        Translation3d tagTranslationInCameraCoords = new Translation3d(Math.sqrt(2), 0, 0);

        // lookup the tag pose
        Pose3d tagInFieldCoords = new Pose3d(1, 1, 0, new Rotation3d(0, 0, 0));

        // don't trust the camera-derived rotation, calculate it instead from the gyro
        Rotation3d tagRotationInCameraCoords = PoseEstimationHelper.tagRotationInCamera(
                tagInFieldCoords.getRotation(),
                cameraRotationInFieldCoords);

        // check that the derived tag rotation is correct
        // because of the pan, the rotation is different.
        assertEquals(Math.PI / 4, tagRotationInCameraCoords.getZ(), DELTA);

        // now we have the corrected camera view
        Transform3d tagInCameraCoords = new Transform3d(
                tagTranslationInCameraCoords,
                tagRotationInCameraCoords);

        // apply the inverted camera transform to the tag to get the camera pose
        // should be moved to the left
        Pose3d cameraInField = PoseEstimationHelper.cameraInField(tagInFieldCoords, tagInCameraCoords);
        assertEquals(0, cameraInField.getTranslation().getX(), DELTA);
        assertEquals(2, cameraInField.getTranslation().getY(), DELTA);
        assertEquals(0, cameraInField.getTranslation().getZ(), DELTA);
        assertEquals(0, cameraInField.getRotation().getX(), DELTA);
        assertEquals(0, cameraInField.getRotation().getY(), DELTA);
        assertEquals(-Math.PI / 4, cameraInField.getRotation().getZ(), DELTA);

        // now apply the camera offset to get the robot pose.
        Pose3d robotInField = cameraInField.transformBy(cameraInRobotCoords.inverse());
        assertEquals(0, robotInField.getTranslation().getX(), DELTA);
        assertEquals(0, robotInField.getTranslation().getY(), DELTA);
        assertEquals(0, robotInField.getTranslation().getZ(), DELTA);
        assertEquals(0, robotInField.getRotation().getX(), DELTA);
        assertEquals(0, robotInField.getRotation().getY(), DELTA);
        assertEquals(Math.PI / 4, robotInField.getRotation().getZ(), DELTA);
    }

    /**
     * Tilt 45 degrees up.
     */
    @Test
    void testTilt() {
        Transform3d cameraInRobotCoords = new Transform3d(
                new Translation3d(),
                new Rotation3d(0, -Math.PI / 4, 0)); // upward tilt is negative pitch

        // gyro input
        Rotation3d robotRotationInFieldCoordsFromGyro = new Rotation3d(0, 0, Math.PI / 4);

        // we use the camera rotation to fix up the camera input
        // note the order here.
        Rotation3d cameraRotationInFieldCoords = cameraInRobotCoords.getRotation()
                .rotateBy(robotRotationInFieldCoordsFromGyro);

        // do we still get the correct pan and tilt values from the combined rotation?
        // the "normal" order is Tate-Bryant so yaw then pitch then roll.
        assertEquals(0, cameraRotationInFieldCoords.getX(), DELTA);
        assertEquals(-Math.PI / 4, cameraRotationInFieldCoords.getY(), DELTA);
        assertEquals(Math.PI / 4, cameraRotationInFieldCoords.getZ(), DELTA);

        // camera input; we ignore the rotation from the camera.
        // because of the tilt, the range (x) is more, and there's downward offset
        Translation3d tagTranslationInCameraCoords = new Translation3d(1, 0, -1);

        // lookup the tag pose
        Pose3d tagInFieldCoords = new Pose3d(1, 1, 0, new Rotation3d(0, 0, 0));

        // don't trust the camera-derived rotation, calculate it instead from the gyro
        Rotation3d tagRotationInCamera = PoseEstimationHelper.tagRotationInCamera(
                tagInFieldCoords.getRotation(),
                cameraRotationInFieldCoords);

        // do we get the right tag rotation?
        // negative roll in camera frame, not sure this is right.
        assertEquals(-0.615, tagRotationInCamera.getX(), DELTA);
        // positive pitch in camera frame, not sure this is right.
        assertEquals(0.524, tagRotationInCamera.getY(), DELTA);
        // negative yaw in camera frame, not sure this is right.
        assertEquals(-0.955, tagRotationInCamera.getZ(), DELTA);

        // now we have the corrected camera view
        Transform3d tagInCameraCoords = new Transform3d(
                tagTranslationInCameraCoords,
                tagRotationInCamera);

        // apply the inverted camera transform to the tag to get the camera pose
        // should be at the origin, panned like the robot, and tilted 45 deg up
        Pose3d cameraInField = PoseEstimationHelper.cameraInField(tagInFieldCoords, tagInCameraCoords);
        assertEquals(0, cameraInField.getTranslation().getX(), DELTA);
        assertEquals(0, cameraInField.getTranslation().getY(), DELTA);
        assertEquals(0, cameraInField.getTranslation().getZ(), DELTA);
        assertEquals(0, cameraInField.getRotation().getX(), DELTA);
        // upward tilt
        assertEquals(-Math.PI / 4, cameraInField.getRotation().getY(), DELTA);
        // same yaw as robot
        assertEquals(Math.PI / 4, cameraInField.getRotation().getZ(), DELTA);

        // now apply the camera offset to get the robot pose.
        Pose3d robotInField = cameraInField.transformBy(cameraInRobotCoords.inverse());
        assertEquals(0, robotInField.getTranslation().getX(), DELTA);
        assertEquals(0, robotInField.getTranslation().getY(), DELTA);
        assertEquals(0, robotInField.getTranslation().getZ(), DELTA);
        assertEquals(0, robotInField.getRotation().getX(), DELTA);
        assertEquals(0, robotInField.getRotation().getY(), DELTA);
        assertEquals(Math.PI / 4, robotInField.getRotation().getZ(), DELTA);
    }

    /**
     * Offset to the left, pan to face the tag, and tilt 45 degrees up. tag view
     * should be a simple tilt from there.
     */
    @Test
    void testTiltWithPandAndOffset() {
        // in robot coords the camera rotation is both tilt and pan
        Transform3d cameraInRobotCoords = new Transform3d(
                new Translation3d(0, Math.sqrt(2), 0),
                new Rotation3d(0, -Math.PI / 4, -Math.PI / 4));

        // gyro input
        Rotation3d robotRotationInFieldCoordsFromGyro = new Rotation3d(0, 0, Math.PI / 4);

        // we use the camera rotation to fix up the camera input
        // note the order here.
        Rotation3d cameraRotationInFieldCoords = cameraInRobotCoords.getRotation()
                .rotateBy(robotRotationInFieldCoordsFromGyro);

        // do we still get the correct pan and tilt values from the combined rotation?
        // the "normal" order is Tate-Bryant so yaw then pitch then roll.
        // in field coords the camera rotation is pure tilt
        assertEquals(0, cameraRotationInFieldCoords.getX(), DELTA);
        assertEquals(-Math.PI / 4, cameraRotationInFieldCoords.getY(), DELTA);
        assertEquals(0, cameraRotationInFieldCoords.getZ(), DELTA);

        // camera input; we ignore the rotation from the camera.
        // because of the tilt, the range (x) is more, and there's downward offset
        Translation3d tagTranslationInCameraCoords = new Translation3d(Math.sqrt(2), 0, -Math.sqrt(2));

        // lookup the tag pose
        Pose3d tagInFieldCoords = new Pose3d(1, 1, 0, new Rotation3d(0, 0, 0));

        // don't trust the camera-derived rotation, calculate it instead from the gyro
        Rotation3d tagRotationInCameraCoords = PoseEstimationHelper.tagRotationInCamera(
                tagInFieldCoords.getRotation(),
                cameraRotationInFieldCoords);

        // do we get the right tag rotation?
        // should be positive pitch
        assertEquals(0, tagRotationInCameraCoords.getX(), DELTA); //
        assertEquals(Math.PI / 4, tagRotationInCameraCoords.getY(), DELTA);
        assertEquals(0, tagRotationInCameraCoords.getZ(), DELTA);

        // now we have the corrected camera view
        Transform3d tagInCameraCoords = new Transform3d(
                tagTranslationInCameraCoords,
                tagRotationInCameraCoords);

        // apply the inverted camera transform to the tag to get the camera pose
        Pose3d cameraInField = PoseEstimationHelper.cameraInField(tagInFieldCoords, tagInCameraCoords);
        assertEquals(-1, cameraInField.getTranslation().getX(), DELTA);
        assertEquals(1, cameraInField.getTranslation().getY(), DELTA);
        assertEquals(0, cameraInField.getTranslation().getZ(), DELTA);
        assertEquals(0, cameraInField.getRotation().getX(), DELTA);
        assertEquals(-Math.PI / 4, cameraInField.getRotation().getY(), DELTA);
        assertEquals(0, cameraInField.getRotation().getZ(), DELTA);

        // now apply the camera offset to get the robot pose.
        Pose3d robotInField = cameraInField.transformBy(cameraInRobotCoords.inverse());
        assertEquals(0, robotInField.getTranslation().getX(), DELTA);
        assertEquals(0, robotInField.getTranslation().getY(), DELTA);
        assertEquals(0, robotInField.getTranslation().getZ(), DELTA);
        assertEquals(0, robotInField.getRotation().getX(), DELTA);
        assertEquals(0, robotInField.getRotation().getY(), DELTA);
        assertEquals(Math.PI / 4, robotInField.getRotation().getZ(), DELTA);
    }

    /**
     * semi-realistic example
     * tag is at R(0,0,PI)t(1,4,1)
     * robot is at R(0,0,-3PI/4)t(3,3,0)
     * camera offset is R(0,-PI/4,-PI/4)t(0,-sqrt(2),1)
     * so tag in camera view should be R(0, PI/4, 0)t(sqrt(2)/2,0-sqrt(2)/2)
     */
    @Test
    void testSemiRealisticExample() {
        // in robot coords the camera rotation is both tilt and pan
        Transform3d cameraInRobotCoords = new Transform3d(
                new Translation3d(0, -Math.sqrt(2), 1),
                new Rotation3d(0, -Math.PI / 4, -Math.PI / 4));

        // gyro input
        Rotation3d robotRotationInFieldCoordsFromGyro = new Rotation3d(0, 0, -3.0 * Math.PI / 4.0);

        // we use the camera rotation to fix up the camera input
        // note the order here.
        Rotation3d cameraRotationInFieldCoords = cameraInRobotCoords.getRotation()
                .rotateBy(robotRotationInFieldCoordsFromGyro);

        // do we still get the correct pan and tilt values from the combined rotation?
        // the "normal" order is Tate-Bryant so yaw then pitch then roll.
        // in field coords the camera rotation is pure tilt
        assertEquals(0, cameraRotationInFieldCoords.getX(), DELTA);
        assertEquals(-Math.PI / 4, cameraRotationInFieldCoords.getY(), DELTA);
        assertEquals(-Math.PI, cameraRotationInFieldCoords.getZ(), DELTA);

        // camera input; we ignore the rotation from the camera.
        // because of the tilt, the range (x) is more, and there's downward offset
        Translation3d tagTranslationInCameraCoords = new Translation3d(Math.sqrt(2) / 2, 0, -Math.sqrt(2) / 2);

        // lookup the tag pose
        Pose3d tagInFieldCoords = new Pose3d(1, 4, 1, new Rotation3d(0, 0, Math.PI));

        // don't trust the camera-derived rotation, calculate it instead from the gyro
        Rotation3d tagRotationInCameraCoords = PoseEstimationHelper.tagRotationInCamera(
                tagInFieldCoords.getRotation(),
                cameraRotationInFieldCoords);

        // do we get the right tag rotation?
        // should be positive pitch
        assertEquals(0, tagRotationInCameraCoords.getX(), DELTA); //
        assertEquals(Math.PI / 4, tagRotationInCameraCoords.getY(), DELTA);
        assertEquals(0, tagRotationInCameraCoords.getZ(), DELTA);

        // now we have the corrected camera view
        Transform3d tagInCameraCoords = new Transform3d(
                tagTranslationInCameraCoords,
                tagRotationInCameraCoords);

        // apply the inverted camera transform to the tag to get the camera pose
        Pose3d cameraInField = PoseEstimationHelper.cameraInField(tagInFieldCoords, tagInCameraCoords);
        assertEquals(2, cameraInField.getTranslation().getX(), DELTA);
        assertEquals(4, cameraInField.getTranslation().getY(), DELTA);
        assertEquals(1, cameraInField.getTranslation().getZ(), DELTA);
        assertEquals(0, cameraInField.getRotation().getX(), DELTA);
        assertEquals(-Math.PI / 4, cameraInField.getRotation().getY(), DELTA);
        assertEquals(-Math.PI, cameraInField.getRotation().getZ(), DELTA);

        // now apply the camera offset to get the robot pose.
        Pose3d robotInField = cameraInField.transformBy(cameraInRobotCoords.inverse());
        assertEquals(3, robotInField.getTranslation().getX(), DELTA);
        assertEquals(3, robotInField.getTranslation().getY(), DELTA);
        assertEquals(0, robotInField.getTranslation().getZ(), DELTA);
        assertEquals(0, robotInField.getRotation().getX(), DELTA);
        assertEquals(0, robotInField.getRotation().getY(), DELTA);
        assertEquals(-3.0 * Math.PI / 4, robotInField.getRotation().getZ(), DELTA);
    }

}
