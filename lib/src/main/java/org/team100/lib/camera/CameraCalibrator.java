package org.team100.lib.camera;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;

import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.logging.Level;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.DoubleLogger;
import org.team100.lib.logging.LoggerFactory.IntLogger;
import org.team100.lib.logging.LoggerFactory.NoisyCalibrationLogger;
import org.team100.lib.network.CameraReader;
import org.team100.lib.util.ArrayUtil;
import org.team100.lib.util.NamedChooser;
import org.wpilib.util.struct.StructBuffer;

/**
 * Calibrate camera intrinsics and distortion using the tag-array target.
 * 
 * Should run in TimedRobot.addPeriodic().
 */
public class CameraCalibrator {
    private static final boolean DEBUG = false;
    /**
     * The prior should be a pretty good guess.
     */
    private static final NoisyCalibration DEFAULT_PRIOR = new NoisyCalibration(
            new Calibration(1000, 1000, 0.0, 500, 500, 0, 0, 0, 0),
            new double[] { 200, 200, 0.1, 100, 100, 0.2, 0.2, 0.2, 0.2 });
    /**
     * Minimum number of frames to give to the solver.
     * 
     * Each frame has up to 400 landmarks. The solver also needs to see landmarks
     * covering the frame, especially in the corners, so it's not just about the
     * number of frames.
     */
    private static final int FRAMES_PER_SOLVE = 6;
    private final LoggerFactory m_log;
    /**
     * Accumulated input for the batch solver.
     * 
     * The solver needs whole frames at once, so the value is just a list of
     * records.
     */
    private final Map<Camera, List<CameraReader.Record<BlipWithCorners>>> m_queue;
    /**
     * The latest time seen so far, per camera
     */
    private final Map<Camera, Double> m_time;

    /**
     * Best estimate so far, used as the prior for the next solve.
     */
    private final Map<Camera, NoisyCalibration> m_estimate;
    /**
     * For each camera, log the noisy calibration.
     */
    private final Map<Camera, NoisyCalibrationLogger> m_loggers;
    private final Map<Camera, IntLogger> m_log_queued;
    private final Map<Camera, IntLogger> m_log_n;
    private final Map<Camera, DoubleLogger> m_log_rmse;
    private final Map<Camera, DoubleLogger> m_log_mae;
    private final Map<Camera, DoubleLogger> m_log_p95;
    private final GtsamCalibrationSolver m_solver;
    private final NamedChooser<Boolean> m_enable;
    /**
     * Non-null when the calibrator is active, to avoid subscribing to many NT
     * updates unnecessarily.
     */
    private CameraReader<BlipWithCorners> m_reader;

    public CameraCalibrator(LoggerFactory parent) {
        m_log = parent.type(this);
        m_queue = new EnumMap<>(Camera.class);
        m_time = new EnumMap<>(Camera.class);
        m_estimate = new EnumMap<>(Camera.class);
        m_loggers = new EnumMap<>(Camera.class);
        m_log_queued = new EnumMap<>(Camera.class);
        m_log_n = new EnumMap<>(Camera.class);
        m_log_rmse = new EnumMap<>(Camera.class);
        m_log_mae = new EnumMap<>(Camera.class);
        m_log_p95 = new EnumMap<>(Camera.class);
        m_solver = new GtsamCalibrationSolver();
        // this is the same as the experiment setup; we need the "onchange".
        String name = "Solve Camera Calibration";
        m_enable = new NamedChooser<>(name);
        m_enable.addDefault(name + " OFF", false);
        m_enable.add(name + " ON", true);
        // m_enable.onChange(this::enable);
    }

    /**
     * Call this periodically, e.g. in TimedRobot.addPeriodic().
     */
    public void execute() {
        if (!enabled())
            return;
        // Boolean enabled = m_enable.getSelected();
        // if (enabled != null && enabled) {
        read();
        solve();
        // }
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
    // // Forget the previous estimates.
    // m_estimate.clear();
    // // Start polling for new camera input.
    // m_reader = new CameraReader<>(
    // "vision",
    // "blips_with_corners",
    // StructBuffer.create(BlipWithCorners.struct),
    // 50);
    // } else {
    // // Stop polling when the command ends.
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
            // Forget the previously-read input.
            m_queue.clear();
            // Forget the previous estimates.
            m_estimate.clear();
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
     */
    private void read() {
        // Each record is a frame, this list should contain many frames from each
        // camera, in arbitrary order.
        List<CameraReader.Record<BlipWithCorners>> records = m_reader.getRecords();
        for (CameraReader.Record<BlipWithCorners> record : records) {
            BlipWithCorners[] allBlips = record.values();
            if (allBlips.length == 0)
                continue;
            Camera camera = record.camera();
            double time = m_time.computeIfAbsent(camera, (c) -> 0.0);
            double frameTime = allBlips[0].getTimestampSec();
            // skip frames that are too soon after the last accepted frame,
            // so that the targets are in different positions.
            if (frameTime < time + 0.5)
                continue;
            m_time.put(camera, frameTime);

            List<CameraReader.Record<BlipWithCorners>> recordList = m_queue.computeIfAbsent(
                    camera, c -> new ArrayList<>());
            // Filter the list to only include calibration target tags.
            List<BlipWithCorners> values = new ArrayList<>();
            for (BlipWithCorners blip : allBlips) {
                if (blip.getId() >= 100) {
                    values.add(blip);
                    if (DEBUG)
                        System.out.printf("blip %s\n", blip);
                }
            }
            if (values.size() > 0) {
                recordList.add(new CameraReader.Record<>(
                        camera, values.toArray(BlipWithCorners[]::new)));
            }
        }
    }

    /**
     * For any queues that are full enough, run the solver and publish the output.
     */
    private void solve() {
        for (Map.Entry<Camera, List<CameraReader.Record<BlipWithCorners>>> perCam : m_queue.entrySet()) {
            Camera camera = perCam.getKey();
            LoggerFactory loggerFactory = m_log.name(camera.name());
            List<CameraReader.Record<BlipWithCorners>> records = perCam.getValue();

            IntLogger qLog = m_log_queued.computeIfAbsent(camera,
                    c -> loggerFactory.intLogger(Level.COMP, "queued"));
            qLog.log(records::size);

            if (records.size() < FRAMES_PER_SOLVE)
                continue;
            NoisyCalibration prior = m_estimate.computeIfAbsent(camera, c -> DEFAULT_PRIOR);
            // the prior is always too confident, so make it much less sure.
            prior = new NoisyCalibration(prior.cal(), ArrayUtil.times(25, prior.sigma()));
            // There are enough frames to run the solver.
            // this can take a long time, don't run it when the robot is doing anything
            // else.
            GtsamCalibrationSolver.Result result = m_solver.solve(prior, records);
            perCam.getValue().clear();
            m_estimate.put(camera, result.result());

            // Log the results.
            // Making a new loggerfactory here is not what we usually do, but it's not
            // bad, these are just names.
            NoisyCalibrationLogger log = m_loggers.computeIfAbsent(camera,
                    c -> loggerFactory.noisyCalibrationLogger(Level.COMP, "calibration"));
            IntLogger nLog = m_log_n.computeIfAbsent(camera,
                    c -> loggerFactory.intLogger(Level.COMP, "N"));
            DoubleLogger rmseLog = m_log_rmse.computeIfAbsent(camera,
                    c -> loggerFactory.doubleLogger(Level.COMP, "RMSE"));
            DoubleLogger maeLog = m_log_mae.computeIfAbsent(camera,
                    c -> loggerFactory.doubleLogger(Level.COMP, "MAE"));
            DoubleLogger p95Log = m_log_p95.computeIfAbsent(camera,
                    c -> loggerFactory.doubleLogger(Level.COMP, "P95"));

            log.log(result::result);
            nLog.log(result::n);
            rmseLog.log(result::rmse);
            maeLog.log(result::mae);
            p95Log.log(result::p95);
        }
    }

}