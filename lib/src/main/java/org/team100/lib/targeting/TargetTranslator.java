package org.team100.lib.targeting;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;

import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Offset;
import org.team100.lib.state.StateSE2;
import org.team100.lib.targeting.Targets.TargetMeasurement;
import org.team100.lib.targeting.network.Target;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Transform sightings into field-relative targets.
 */
public class TargetTranslator {
    private static final boolean DEBUG = false;

    /** Ignore sightings farther away than this. */
    private static final double MAX_DISTANCE = 4.0;

    /** state = f(takt seconds) from history. */
    private final DoubleFunction<StateSE2> m_history;

    public TargetTranslator(DoubleFunction<StateSE2> history) {
        m_history = history;
    }

    List<TargetMeasurement> convert(Camera camera, Target[] sights) {
        if (DEBUG)
            System.out.println("TargetTranslator.convert()");
        List<TargetMeasurement> measurements = new ArrayList<>();
        for (Target target : sights) {
            // server timestamp in sec
            double timeSec = (double) target.getTimestamp() / 1e6;
            Rotation3d sight = target.sight();
            if (DEBUG)
                System.out.printf("sight %s\n", sight);
            Pose2d robotPose = m_history.apply(timeSec).pose();
            if (DEBUG)
                System.out.printf("pose %s\n", robotPose);
            // note this is the z-bore offset
            Transform3d cameraOffset = Offset.get(camera).offset();
            if (DEBUG)
                System.out.printf("offset %s\n", cameraOffset);
            Optional<Translation2d> ot = TargetLocalizer.cameraRotToFieldRelative(
                    robotPose,
                    cameraOffset,
                    sight);
            if (ot.isEmpty())
                continue;
            Translation2d t = ot.get();
            double distance = t.getDistance(robotPose.getTranslation());
            if (distance > MAX_DISTANCE) {
                if (DEBUG) {
                    System.out.println("Target is too far away.");
                    System.out.printf("%s %s %f", t, robotPose, distance);
                }
                continue;
            }
            measurements.add(new TargetMeasurement(timeSec, t));
        }
        return measurements;
    }

}
