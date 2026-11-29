package org.team100.lib.localization;

import org.team100.lib.util.StrUtil;
import org.wpilib.math.geometry.CoordinateSystem;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * Static methods used to interpret camera input.
 */
public class PoseEstimationHelper {
    private static final boolean DEBUG = true;

    /**
     * Invert the camera-to-tag, to get tag-to-camera.
     * Compose field-to-tag with tag-to-camera, to get field-to-camera.
     * Invert robot-to-camera, to get camera-to-robot.
     * Compose field-to-camera with camera-to-robot, to get field-to-robot.
     *
     * 
     * @param cameraInRobot Robot-to-camera, offset from Camera.java
     * @param tagInField    Field-to-tag, canonical pose from the JSON file
     * @param tagInCamera   Camera-to-tag, what the camera sees
     */
    public static Pose3d robotInField(
            Transform3d cameraInRobot,
            Pose3d tagInField,
            Transform3d tagInCamera) {
        if (DEBUG) {
            System.out.println("robotInField");
            System.out.printf("robot to camera %s\n", StrUtil.toStr(cameraInRobot));
            System.out.printf("field to tag %s\n", StrUtil.poseStr(tagInField));
            System.out.printf("camera to tag %s\n", StrUtil.toStr(tagInCamera));
        }

        // Camera in field frame.
        Pose3d cameraInField = cameraInField(tagInField, tagInCamera);
        if (DEBUG)
            System.out.printf("cameraInField %s\n", StrUtil.poseStr(cameraInField));
        // Robot in field frame.
        return robotInField(cameraInField, cameraInRobot);
    }

    ////////////
    //
    // Package-private below, don't use these.

    /**
     * Given the gyro rotation and the camera offset, return the camera absolute
     * rotation.
     */
    static Rotation3d cameraRotationInField(Transform3d cameraInRobot, Rotation3d gyroRotation) {
        return cameraInRobot.getRotation().rotateBy(gyroRotation);
    }

    /**
     * Because the camera's estimate of tag rotation isn't very accurate, this
     * synthesizes an estimate using the tag rotation in field frame (from json) and
     * the camera rotation in field frame (from gyro).
     */
    static Rotation3d tagRotationInCamera(
            Rotation3d tagRotationInField,
            Rotation3d cameraRotationInField) {
        return tagRotationInField.rotateBy(cameraRotationInField.inverse());
    }

    /**
     * Invert the camera-to-tag, to get tag-to-camera.
     * Compose field-to-tag with tag-to-camera, to get field-to-camera.
     * 
     * TODO: get rid of this? or make the two orientations consistent.
     * 
     * @param fieldToTag  NOTE! this is now "out of the page" orientation
     * @param cameraToTag NOTE! this is still "into the page" for now.
     */
    static Pose3d cameraInField(Pose3d fieldToTag, Transform3d cameraToTag) {
        if (DEBUG) {
            System.out.printf("fieldToTag %s\n", StrUtil.poseStr(fieldToTag));
            System.out.printf("cameraToTag %s\n", StrUtil.toStr(cameraToTag));
        }
        Transform3d tagToCamera = cameraToTag.inverse();
        if (DEBUG) {
            System.out.printf("c2t %s\n", StrUtil.toStr(tagToCamera));
        }
        // change the tag pose basis from z-normal to x-normal
        // tagToCamera = CoordinateSystem.convert(tagToCamera, CoordinateSystem.EDN(), CoordinateSystem.NWU());
        // find field-to-camera and then rotate back to the camera orientation.
        return fieldToTag
                .transformBy(tagToCamera);
                // .rotateBy(new Rotation3d(-Math.PI / 2, 0, -Math.PI / 2));
    }

    /**
     * Invert robot-to-camera, to get camera-to-robot.
     * Compose field-to-camera with camera-to-robot, to get field-to-robot.
     */
    static Pose3d robotInField(Pose3d cameraInField, Transform3d cameraInRobot) {
        return cameraInField.transformBy(cameraInRobot.inverse());
    }
}
