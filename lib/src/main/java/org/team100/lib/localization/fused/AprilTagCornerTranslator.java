package org.team100.lib.localization.fused;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;

import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Offset;
import org.team100.lib.geometry.Metrics;
import org.team100.lib.localization.PoseEstimationHelper;
import org.team100.lib.localization.PoseFromCorners;
import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.logging.Level;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.Transform3dLogger;
import org.team100.lib.uncertainty.NoisyPose2d;
import org.team100.lib.uncertainty.VisionNoise;
import org.team100.lib.util.StrUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * Translates a list of camera observations into a list of robot poses.
 */
public class AprilTagCornerTranslator {
    private static final boolean DEBUG = false;

    private final FieldTagMap m_layout;
    private final PoseFromCorners m_estimator;

    private final LoggerFactory m_log_cameraToTag_factory;
    private final LoggerFactory m_log_robotToTag_factory;
    private final Map<String, Transform3dLogger> m_log_cameraToTag;
    private final Map<String, Transform3dLogger> m_log_tagInRobot;

    public AprilTagCornerTranslator(
            LoggerFactory parent,
            FieldTagMap layout) {
        LoggerFactory log = parent.type(this);
        LoggerFactory calLog = log.name("calibration");
        m_layout = layout;
        m_estimator = new PoseFromCorners();
        m_log_cameraToTag_factory = calLog.name("camera to tag");
        m_log_robotToTag_factory = calLog.name("robot to tag");
        m_log_cameraToTag = new HashMap<>();
        m_log_tagInRobot = new HashMap<>();
    }

    /**
     * Compute the robot pose and put it in the pose estimator.
     */
    public List<VisionMeasurement> convert(Camera camera, BlipWithCorners[] blips) {

        // this is now the true offset from robot to camera with z bore.
        Transform3d cameraOffset = Offset.get(camera).offset();

        if (blips.length == 0) {
            if (DEBUG)
                System.out.println("no blips!");
        }

        List<VisionMeasurement> measurements = new ArrayList<>();
        for (int i = 0; i < blips.length; ++i) {
            BlipWithCorners blip = blips[i];

            int id = blip.getId();
            double blipTimeSec = (double) blip.getTimestamp() / 1e6;
            Optional<Pose3d> tagInFieldOpt = m_layout.getTagPose(id);
            if (!tagInFieldOpt.isPresent()) {
                // This shouldn't happen, but it does.
                System.out.printf("WARNING: no tag for id %d\n", id);
                continue;
            }
            // transform from world to tag with +x out-of-page.
            Pose3d tagInField = tagInFieldOpt.get();

            // Camera-to-tag.
            Transform3d cameraToTag = m_estimator.pose(camera, blip);
            if (DEBUG)
                System.out.printf("camera to tag: %s\n", StrUtil.toStr(cameraToTag));
            if (i == 0) {
                // Only log the first tag seen; for calibration we really only see one.
                logCalibration(camera, cameraToTag);
            }

            // the camera-to-tag transform yields a tag pose with 

            // Compute the pose implied by the vision input.
            Pose2d robotPose2d = robotPose2d(cameraOffset, tagInField, cameraToTag);

            if (DEBUG) {
                System.out.printf("tagInField %s\n", StrUtil.poseStr(tagInField));
                System.out.printf("robotPose2d %s\n", StrUtil.poseStr(robotPose2d));
            }

            double offAxisAngleRad = Metrics.offAxisAngleRad(cameraToTag);
            NoisyPose2d noisyMeasurement = new NoisyPose2d(
                    robotPose2d,
                    VisionNoise.get(
                            cameraToTag.getTranslation().getNorm(),
                            offAxisAngleRad));

            measurements.add(new VisionMeasurement(blipTimeSec, noisyMeasurement));
        }
        return measurements;
    }

    /**
     * Compute the robot pose implied by the vision input.
     * 
     * @param cameraInRobot camera offset from robot to camera with z bore
     * @param tagInField    tag pose from JSON, with out-of-the-page +x
     * @param tagInCamera   from camera (z-bore, x-right) to tag (x-out-of-page).
     */
    private Pose2d robotPose2d(
            Transform3d cameraInRobot,
            Pose3d tagInField,
            Transform3d tagInCamera) {
        if (DEBUG)
            System.out.println("robotPose2d");
        Pose3d robotPose3d = PoseEstimationHelper.robotInField(
                cameraInRobot, tagInField, tagInCamera);
        if (DEBUG)
            System.out.printf("robot pose %s\n", StrUtil.poseStr(robotPose3d));
        return robotPose3d.toPose2d();
    }

    void logCalibration(Camera camera, Transform3d cameraToTag) {
        Transform3dLogger logCameraToTag = m_log_cameraToTag.computeIfAbsent(
                camera.name(),
                (x) -> m_log_cameraToTag_factory.transform3dLogger(Level.TRACE, x));
        logCameraToTag.log(() -> cameraToTag);
        // when correctly calibrated, this should match the actual robot-to-tag
        Transform3dLogger logRobotToTag = m_log_tagInRobot.computeIfAbsent(
                camera.name(),
                (x) -> m_log_robotToTag_factory.transform3dLogger(Level.TRACE, x));
        Transform3d robotToTag = Offset.get(camera).offset().plus(cameraToTag);
        logRobotToTag.log(() -> robotToTag);
    }
}
