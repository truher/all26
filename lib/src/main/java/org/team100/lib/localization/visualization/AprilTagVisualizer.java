package org.team100.lib.localization.visualization;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleFunction;

import org.team100.lib.coherence.Takt;
import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.logging.Level;
import org.team100.lib.logging.LogPoller;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.StructArrayLogger;
import org.team100.lib.network.CameraReader;
import org.team100.lib.state.StateSE2;
import org.team100.lib.util.NamedChooser;
import org.team100.lib.util.TrailingHistory;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.util.struct.StructBuffer;

/**
 * Listens for camera updates, uses the robot's current pose estimate to paint
 * the tag's "apparent position" on the Field2d widget, and in AdvantageScope
 * using the Vision Target feature.
 * 
 * Each apparent tag position should match the actual position, if the cameras
 * are calibrated correctly, and if the camera/robot clocks are in sync.
 * 
 * This is kinda useful for debugging, but it's not *that* useful. It used to be
 * part of AprilTagCornerRobotLocalizer.
 */
public class AprilTagVisualizer {
    record Measurement(double timestamp, Pose3d pose) {
    }

    /** Maximum age of the sights we publish for diagnosis. */
    private static final double HISTORY_DURATION = 1.0;
    private final AprilTagVisualizationTranslator m_translator;
    private final TrailingHistory<Pose3d> m_allTags;
    private final StructArrayLogger<Pose2d> m_log_allTags;
    private final NamedChooser<Boolean> m_enable;
    private CameraReader<BlipWithCorners> m_reader;

    public AprilTagVisualizer(
            LoggerFactory fieldLogger,
            DoubleFunction<StateSE2> history) {
        m_translator = new AprilTagVisualizationTranslator(history);
        m_allTags = new TrailingHistory<>();
        m_log_allTags = fieldLogger.structArrayLogger(Level.DEBUG, "all tags", Pose2d.struct);

        // this is the same as the experiment setup; we need the "onchange".
        String name = "Show Tags";
        m_enable = new NamedChooser<>(name);
        m_enable.addDefault(name + " OFF", false);
        m_enable.add(name + " ON", true);
        // m_enable.onChange(this::enable);

        LogPoller.register(this::log);
    }

    // private void enable(Boolean enabled) {
    // if (enabled != null && enabled) {
    // // Start polling for new camera input.
    // m_reader = new CameraReader<>(
    // "vision",
    // "blips_with_corners",
    // StructBuffer.create(BlipWithCorners.struct));
    // } else {
    // // Stop polling.
    // m_reader.close();
    // m_reader = null;
    // }
    // // Whether we're turning it on or off, we want to
    // // erase the history, so:
    // // clear the history
    // m_allTags.evict(Double.MAX_VALUE);
    // // clear the view
    // m_log_allTags.log(() -> new Pose2d[0]);
    // }

    /** Return true if we should proceed */
    private boolean enabled() {
        Boolean enable = m_enable.getSelected();
        if (m_reader == null) {
            // currently disabled
            if (enable == null || enable == false) {
                // should be disabled
                return false;
            }
            // should enable
            m_reader = new CameraReader<>(
                    "vision",
                    "blips_with_corners",
                    StructBuffer.create(BlipWithCorners.struct));
            m_allTags.evict(Double.MAX_VALUE);
            m_log_allTags.log(() -> new Pose2d[0]);
            return true;
        } else {
            // currently enabled
            if (enable != null && enable == true) {
                // should be enabled
                return true;
            }
            // should disable
            m_reader.close();
            m_reader = null;
            m_allTags.evict(Double.MAX_VALUE);
            m_log_allTags.log(() -> new Pose2d[0]);
            return false;
        }
    }

    private void log() {
        if (!enabled())
            return;
        // Boolean enabled = m_enable.getSelected();
        // if (enabled == null || !enabled)
        // return;
        List<Measurement> measurements = read();
        consumeMeasurements(measurements);
    }

    private List<Measurement> read() {
        // Read all the pending input.
        List<CameraReader.Record<BlipWithCorners>> records = m_reader.getRecords();
        List<Measurement> measurements = new ArrayList<>();
        for (CameraReader.Record<BlipWithCorners> r : records) {
            measurements.addAll(m_translator.convert(r.camera(), r.values()));
        }
        return measurements;
    }

    private void consumeMeasurements(List<Measurement> measurements) {
        // Clean the history, relative to the current moment.
        // Previously, eviction only occurred when the robot could see something.
        double deadline = Takt.get() - HISTORY_DURATION;
        m_allTags.evict(deadline);
        for (Measurement m : measurements) {
            m_allTags.add(m.timestamp, m.pose);
        }
        m_log_allTags.log(
                () -> m_allTags.getAll().stream()
                        .map(x -> x.toPose2d()).toArray(Pose2d[]::new));
    }

    public void close() {
        m_enable.close();
    }

}
