package org.team100.lib.localization.visualization;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;

import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Offset;
import org.team100.lib.localization.PoseFromCorners;
import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.localization.visualization.AprilTagVisualizer.Measurement;
import org.team100.lib.logging.Level;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.DoubleLogger;
import org.team100.lib.state.StateSE2;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * Convert an array of BlipsWithCorners into a list of
 * AprilTagVisualizer.Measurement
 */
public class AprilTagVisualizationTranslator {
    private final DoubleFunction<StateSE2> m_history;
    private final PoseFromCorners m_estimator;

    public AprilTagVisualizationTranslator(DoubleFunction<StateSE2> history) {
        m_history = history;
        m_estimator = new PoseFromCorners();
    }

    public List<Measurement> convert(Camera camera, BlipWithCorners[] blips) {
        Transform3d cameraOffset = Offset.get(camera).offset();
        List<Measurement> measurements = new ArrayList<>();
        for (BlipWithCorners blip : blips) {
            Transform3d cameraToTag = m_estimator.pose(camera, blip);
            double blipTimeSec = (double) blip.getTimestamp() / 1e6;
            Pose2d pose = sample(blipTimeSec);
            Pose3d fieldToTag = fieldToTag(cameraOffset, pose, cameraToTag);
            measurements.add(new Measurement(blipTimeSec, fieldToTag));
        }
        return measurements;
    }

    /** Sample the robot pose history at the frame timestamp. */
    private Pose2d sample(double timestamp) {
        // Note this pulls from the *old history*, not the *odometry-updated history*,
        // because we don't care about the latest odometry update.
        //
        // Because the camera delay is much more than the odometry delay, we're always
        // trying to write history from several cycles ago (followed by replay). It's ok
        // for new odometry to be the last thing.
        return m_history.apply(timestamp).pose();
    }

    /**
     * Use the pose sample, camera offset, and tag-in-camera transform to estimate
     * the tag pose in the field frame.
     * 
     * @param robotToCamera from robot to z-bore camera
     * @param pose          from field to robot 2d
     * @param cameraToTag   from z-bore camera to x-out-of-page tag
     */
    private Pose3d fieldToTag(
            Transform3d robotToCamera, Pose2d pose, Transform3d cameraToTag) {
        Pose3d fieldToRobot = new Pose3d(pose);
        // Field-to-robot plus robot-to-camera = field-to-camera
        Pose3d fieldToCamera = fieldToRobot.transformBy(robotToCamera);
        // Given the historical pose, where do we think the tag is?
        return fieldToCamera.transformBy(cameraToTag);
    }

}
