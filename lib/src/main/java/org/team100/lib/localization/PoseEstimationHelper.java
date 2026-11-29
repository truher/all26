package org.team100.lib.localization;

import org.team100.lib.util.StrUtil;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * Static methods used to interpret camera input.
 */
public class PoseEstimationHelper {
    private static final boolean DEBUG = false;

    /**
     * Invert the camera-to-tag, to get tag-to-camera.
     * Compose field-to-tag with tag-to-camera, to get field-to-camera.
     * Invert robot-to-camera, to get camera-to-robot.
     * Compose field-to-camera with camera-to-robot, to get field-to-robot.
     *
     * 
     * @param cameraInRobot Robot-to-camera (z-bore x-right)
     * @param tagInField    Field-to-tag, canonical pose from the JSON file
     * @param tagInCamera   from camera (z-bore, x-right) to tag (x-out-of-page).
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

    //////
    //
    // Package-private below, don't use these.

    /**
     * Invert the camera-to-tag, to get tag-to-camera.
     * Compose field-to-tag with tag-to-camera, to get field-to-camera.
     * 
     * 
     * @param fieldToTag  world to x-out-of-page tag
     * @param tagInCamera from camera (z-bore, x-right) to tag (x-out-of-page).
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
        // tagToCamera = CoordinateSystem.convert(tagToCamera, CoordinateSystem.EDN(),
        // CoordinateSystem.NWU());
        // find field-to-camera and then rotate back to the camera orientation.
        return fieldToTag
                .transformBy(tagToCamera);
        // .rotateBy(new Rotation3d(-Math.PI / 2, 0, -Math.PI / 2));
    }

    /**
     * Invert robot-to-camera, to get camera-to-robot.
     * Compose field-to-camera with camera-to-robot, to get field-to-robot.
     */
    static Pose3d robotInField(Pose3d fieldToCamera, Transform3d robotToCamera) {
        return fieldToCamera.transformBy(robotToCamera.inverse());
    }
}
