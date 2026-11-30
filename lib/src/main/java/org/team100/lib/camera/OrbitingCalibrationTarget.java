package org.team100.lib.camera;

import java.util.List;
import java.util.function.Supplier;

import org.team100.lib.coherence.Takt;
import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.state.StateSE2;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * Supply tags for calibration, using the large CalibrationTarget array.
 */
public class OrbitingCalibrationTarget {

    private final Supplier<StateSE2> m_state;

    public OrbitingCalibrationTarget(Supplier<StateSE2> state) {
        m_state = state;
    }

    public Iterable<FieldTag100> get() {
        if (!Experiments.INSTANCE.enabled(Experiment.OrbitCalibration))
            return List.of();
        // current robot pose, plus a bit of z to get to the level of the cameras.
        Pose3d robot = new Pose3d(m_state.get().pose())
                .plus(new Transform3d(0, 0, 0.25, Rotation3d.ZERO));
        // offset is based on time.
        double t = Takt.get();
        // orbit around the robot every 10 seconds
        Transform3d theta = new Transform3d(
                0, 0, 0, new Rotation3d(
                        0,
                        -0.5 + 0.25 * Math.sin(t),
                        t * Math.PI / 5));
        Transform3d r = new Transform3d(
                1.5,
                0.36,
                -0.36,
                new Rotation3d(
                        0,
                        0.3 * Math.sin(t / 2),
                        0.3 * Math.sin(t / 3) + Math.PI));
        Pose3d transform = robot.plus(theta).plus(r);
        CalibrationTarget target = new CalibrationTarget(transform, 1);
        return target.all();
    }

}
