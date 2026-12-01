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
     * Minimum number of frames to give to the solver.
     * 
     * Each frame has up to 400 landmarks. The solver also needs to see landmarks
     * covering the frame, especially in the corners, so it's not just about the
     * number of frames.
     */
    private static final int FRAMES_PER_SOLVE = 10;
    private final LoggerFactory m_log;
    /**
     * Accumulated input for the batch solver.
     * 
     * The solver needs whole frames at once, so the value is just a list of
     * records.
     */
    private final Map<Camera, List<CameraReader.Record<BlipWithCorners>>> m_queue;
    /**
     * For each camera, log the noisy calibration.
     */
    private final Map<Camera, NoisyCalibrationLogger> m_loggers;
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
        m_loggers = new EnumMap<>(Camera.class);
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
        m_enable.onChange(this::enable);
    }

    /**
     * Call this periodically, e.g. in TimedRobot.addPeriodic().
     */
    public void execute() {
        Boolean enabled = m_enable.getSelected();
        if (enabled != null && enabled) {
            read();
            solve();
        }
    }

    /**
     * Updated by the chooser.
     */
    private void enable(Boolean enabled) {
        if (enabled != null && enabled) {
            // Forget the previously-read input.
            m_queue.clear();
            // Start polling for new camera input.
            m_reader = new CameraReader<>(
                    "vision",
                    "blips_with_corners",
                    StructBuffer.create(BlipWithCorners.struct),
                    50);
        } else {
            // Stop polling when the command ends.
            m_reader.close();
            m_reader = null;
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
            Camera camera = record.camera();
            List<CameraReader.Record<BlipWithCorners>> recordList = m_queue.computeIfAbsent(
                    camera, (c) -> new ArrayList<>());

            // Filter the list to only include calibration target tags.
            List<BlipWithCorners> values = new ArrayList<>();
            for (BlipWithCorners blip : record.values()) {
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
            List<CameraReader.Record<BlipWithCorners>> records = perCam.getValue();
            if (records.size() < FRAMES_PER_SOLVE)
                continue;
            // There are enough frames to run the solver.

            // for now truncate the list, to make it go faster.
            records = records.subList(0, Math.min(records.size(), 4));

            GtsamCalibrationSolver.Result result = m_solver.solve(records);
            perCam.getValue().clear();

            // Log the results.
            // Making a new loggerfactory here is not what we usually do, but it's not
            // bad, these are just names.
            LoggerFactory loggerFactory = m_log.name(camera.name());
            NoisyCalibrationLogger log = m_loggers.computeIfAbsent(camera,
                    (c) -> loggerFactory.noisyCalibrationLogger(Level.COMP, "calibration"));
            IntLogger nLog = m_log_n.computeIfAbsent(camera,
                    (c) -> loggerFactory.intLogger(Level.COMP, "N"));
            DoubleLogger rmseLog = m_log_rmse.computeIfAbsent(camera,
                    (c) -> loggerFactory.doubleLogger(Level.COMP, "RMSE"));
            DoubleLogger maeLog = m_log_mae.computeIfAbsent(camera,
                    (c) -> loggerFactory.doubleLogger(Level.COMP, "MAE"));
            DoubleLogger p95Log = m_log_p95.computeIfAbsent(camera,
                    (c) -> loggerFactory.doubleLogger(Level.COMP, "P95"));

            log.log(result::result);
            nLog.log(result::n);
            rmseLog.log(result::rmse);
            maeLog.log(result::mae);
            p95Log.log(result::p95);
        }
    }

}