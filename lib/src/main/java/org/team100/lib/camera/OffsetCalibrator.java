package org.team100.lib.camera;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.logging.Level;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.DoubleLogger;
import org.team100.lib.logging.LoggerFactory.IntLogger;
import org.team100.lib.logging.LoggerFactory.NoisyTransform3dLogger;
import org.team100.lib.network.CameraReader;
import org.team100.lib.util.NamedChooser;
import org.wpilib.util.struct.StructBuffer;

/**
 * Offset calibration worker, should run in TimedRobot.addPeriodic().
 * 
 * Set a tag in a known location relative to the robot, and then turn this on,
 * and it will log the transform from the camera pose to the tag pose. Use that
 * transform in
 * 
 * Finds one tag per camera, sets tag to the origin, solves for camera pose,
 * publishes it.
 * 
 * This reads the camera for awhile (30 frames), in order to get enough data for
 * the model to come up with a good estimate.
 * 
 * The tag should be stationary during this time!
 */
public class OffsetCalibrator {

    /**
     * Minimum number of blips required to run the solver.
     * 
     * The setup should be motionless during the calibration, so every blip should
     * be approximately the same. Running multiples makes the model more confident,
     * and averages out whatever little errors might exist (though it cannot average
     * out calibration error!).
     */
    private static final int BLIPS_PER_SOLVE = 30;
    private final LoggerFactory m_log;
    /**
     * Accumulated input for the batch solver.
     * 
     * The solver looks at one camera camera pose, and one tag pose, at a time, with
     * multiple sightings ("blips") of the combination, so this queue accumulates a
     * list of blips for each (camera, tag) combination.
     */
    private final Map<Camera, Map<Integer, List<BlipWithCorners>>> m_queue;
    /**
     * For each camera, for each tag, log the noisy transform.
     */
    private final Map<Camera, Map<Integer, NoisyTransform3dLogger>> m_loggers;

    private final Map<Camera, Map<Integer, IntLogger>> m_log_n;
    private final Map<Camera, Map<Integer, DoubleLogger>> m_log_rmse;
    private final Map<Camera, Map<Integer, DoubleLogger>> m_log_mae;
    private final Map<Camera, Map<Integer, DoubleLogger>> m_log_p95;

    private final GtsamOffsetSolver m_solver;
    private final NamedChooser<Boolean> m_enable;
    /**
     * Non-null when the calibrator is active, to avoid subscribing to many NT
     * updates unnecessarily.
     */
    private CameraReader<BlipWithCorners> m_reader;

    public OffsetCalibrator(LoggerFactory parent) {
        m_log = parent.type(this);
        m_queue = new EnumMap<>(Camera.class);
        m_loggers = new EnumMap<>(Camera.class);
        m_log_n = new EnumMap<>(Camera.class);
        m_log_rmse = new EnumMap<>(Camera.class);
        m_log_mae = new EnumMap<>(Camera.class);
        m_log_p95 = new EnumMap<>(Camera.class);
        m_solver = new GtsamOffsetSolver(FieldTag100.FIELD_TAG_SIZE_M);
        // this is the same as the experiment setup; we need the "onchange".
        String name = "Solve Camera->Tag";
        m_enable = new NamedChooser<>(name);
        m_enable.addDefault(name + " OFF", false);
        m_enable.add(name + " ON", true);
        // m_enable.onChange(this::enable);
    }

    /**
     * This should be called periodically, e.g. in TimedRobot.addPeriodic().
     */
    public void execute() {
        if (!enabled())
            return;
        // Boolean enabled = m_enable.getSelected();
        // if (enabled == null || !enabled)
        // return;
        read();
        solve();
    }

    public void close() {
        m_enable.close();
    }

    /**
     * Updated by the chooser.
     */
    // private void enable(Boolean enabled) {
    // if (enabled != null && enabled) {
    // // Forget the previously-read input.
    // m_queue.clear();
    // // Start polling for new camera input.
    // m_reader = new CameraReader<>(
    // "vision",
    // "blips_with_corners",
    // StructBuffer.create(BlipWithCorners.struct),
    // 50);
    // } else {
    // // Stop polling.
    // m_reader.close();
    // m_reader = null;
    // }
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
            return false;
        }
    }

    /**
     * Read input and add it to the appropriate queue.
     * 
     * The queue is per-camera, per-tag, because there is a separate solution for
     * each.
     */
    private void read() {
        List<CameraReader.Record<BlipWithCorners>> records = m_reader.getRecords();
        for (CameraReader.Record<BlipWithCorners> record : records) {
            Camera camera = record.camera();
            BlipWithCorners[] blips = record.values();

            Map<Integer, List<BlipWithCorners>> camQueue = m_queue.computeIfAbsent(
                    camera, (c) -> new HashMap<>());
            for (int i = 0; i < blips.length; ++i) {
                BlipWithCorners blip = blips[i];
                int tagId = blip.getId();
                // ignore the calibration target tags (since there are so many).
                if (tagId >= 100)
                    continue;
                List<BlipWithCorners> camTagList = camQueue.computeIfAbsent(
                        tagId, x -> new ArrayList<>());
                camTagList.add(blip);
            }
        }
    }

    /**
     * For any queues that are full enough, run the solver and publish the output.
     */
    private void solve() {
        for (Map.Entry<Camera, Map<Integer, List<BlipWithCorners>>> perCam : m_queue.entrySet()) {
            Camera camera = perCam.getKey();
            for (Map.Entry<Integer, List<BlipWithCorners>> perTag : perCam.getValue().entrySet()) {
                int tagId = perTag.getKey();
                List<BlipWithCorners> blips = perTag.getValue();
                if (blips.size() < BLIPS_PER_SOLVE)
                    continue;
                // There are enough blips to run the solver.
                GtsamOffsetSolver.Result result = m_solver.solve(camera, blips);
                perTag.getValue().clear();

                // Log the results.
                // Making a new loggerfactory here is not what we usually do, but it's not
                // bad, these are just names.
                LoggerFactory loggerFactory = m_log
                        .name(camera.name()).name(Integer.toString(tagId));
                Map<Integer, NoisyTransform3dLogger> camT = m_loggers.computeIfAbsent(
                        camera, c -> new HashMap<>());
                NoisyTransform3dLogger log = camT.computeIfAbsent(
                        tagId, x -> loggerFactory.noisyTransform3dLogger(
                                Level.COMP, "transform"));
                Map<Integer, IntLogger> camN = m_log_n.computeIfAbsent(
                        camera, c -> new HashMap<>());
                Map<Integer, DoubleLogger> camRMSE = m_log_rmse.computeIfAbsent(
                        camera, c -> new HashMap<>());
                Map<Integer, DoubleLogger> camMAE = m_log_mae.computeIfAbsent(
                        camera, c -> new HashMap<>());
                Map<Integer, DoubleLogger> camP95 = m_log_p95.computeIfAbsent(
                        camera, c -> new HashMap<>());

                IntLogger logN = camN.computeIfAbsent(
                        tagId, x -> loggerFactory.intLogger(Level.COMP, "N"));
                DoubleLogger logRMSE = camRMSE.computeIfAbsent(
                        tagId, x -> loggerFactory.doubleLogger(Level.COMP, "RMSE"));
                DoubleLogger logMAE = camMAE.computeIfAbsent(
                        tagId, x -> loggerFactory.doubleLogger(Level.COMP, "MAE"));
                DoubleLogger logP95 = camP95.computeIfAbsent(
                        tagId, x -> loggerFactory.doubleLogger(Level.COMP, "P95"));

                log.log(result::result);
                logN.log(result::n);
                logRMSE.log(result::rmse);
                logMAE.log(result::mae);
                logP95.log(result::p95);
            }
        }
    }

}
