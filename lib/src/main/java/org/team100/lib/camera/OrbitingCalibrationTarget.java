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

    private final List<Transform3d> m_offsets;
    private final Supplier<StateSE2> m_state;

    public OrbitingCalibrationTarget(Supplier<StateSE2> state) {
        m_state = state;
        // +x on the bore of each camera
        m_offsets = List.of(
                Offset.get(Camera.SIM0).offset().plus(Offset.FIX.inverse()),
                Offset.get(Camera.SIM1).offset().plus(Offset.FIX.inverse()),
                Offset.get(Camera.SIM2).offset().plus(Offset.FIX.inverse()),
                Offset.get(Camera.SIM3).offset().plus(Offset.FIX.inverse()));
    }

    public Iterable<FieldTag100> get() {
        if (!Experiments.INSTANCE.enabled(Experiment.OrbitCalibration))
            return List.of();
        // current robot pose.
        Pose3d robot = new Pose3d(m_state.get().pose());
        // offset is based on time.
        double t = Takt.get();
        // 4 sec on each camera, 4 cameras
        Transform3d offset = m_offsets.get((int) (t / 4) % 4);
        // 1m away
        Transform3d out = new Transform3d(0.75, 0, 0, new Rotation3d());
        // one turn in 4 sec
        Transform3d roll = new Transform3d(0, 0, 0, new Rotation3d((t / 4) * 2 * Math.PI, 0, 0));
        // fixed pitch
        Transform3d pitch = new Transform3d(0, 0, 0, new Rotation3d(0, Math.PI / 4, 0));
        // orbit slightly
        Transform3d out2 = new Transform3d(-0.1, 0, 0, new Rotation3d());
        // point the tag normal at the camera
        Transform3d tag = new Transform3d(0, 0, 0, new Rotation3d(0, 0, Math.PI));

        Pose3d transform = robot.plus(offset).plus(out).plus(roll)
                .plus(pitch).plus(out2).plus(roll.inverse()).plus(tag)
                .plus(CalibrationTarget.center().inverse());
        CalibrationTarget target = new CalibrationTarget(transform, 1);
        return target.all();
    }

}
