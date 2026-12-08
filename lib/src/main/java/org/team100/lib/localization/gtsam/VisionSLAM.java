package org.team100.lib.localization.gtsam;

import java.util.Collection;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;

import org.team100.lib.camera.Distortion;
import org.team100.lib.camera.Intrinsic;
import org.team100.lib.localization.map.FieldTag100;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

import gtsam.FixedLagSmoother.KeyTimestampMap;
import gtsam.Key;
import gtsam.NonlinearFactorGraph;
import gtsam.PlanarProjectionFactor2;
import gtsam.Point3;
import gtsam.Pose3;
import gtsam.PoseToPointFactorPose3Point3;
import gtsam.PriorFactor;
import gtsam.Values;
import gtsam.Vector;
import gtsam.Vector2;
import gtsam.Vector3;
import gtsam.shared_ptr;
import gtsam.noiseModel.Diagonal;

/**
 * Handle vision input using a factor with variable landmarks, instead of the
 * fixed landmarks used in Vision.java.
 * 
 * This approach may be more tolerant of very-wrong tag placement (e.g.
 * hand-held), and should always be able to come up with a solution. It might be
 * useful for "reset" events, where the fixed-landmark approach fails.
 * 
 * It could be better in all respects, so we should try it and see.
 * 
 * Initially I tried using values without timestamps, but that creates
 * ever-larger LinearContainerFactors, and is clearly not what you're supposed
 * to do. So instead, we add landmarks when they're seen, and let the smoother
 * age them out.
 * 
 * To make them easy to read, we segment the key
 * 
 * * one letter describing what it is (e.g. "x" == robot pose)
 * * N digits of "time", e.g.
 * * four digits of "id"
 * 
 * examples:
 * 
 * * x149403055263000 = robot at time t
 * * t149403055263010 = tag 1 at time t
 * * c149403055263013 = tag 1, corner 3, time t
 * 
 * The graph architecture is as follows:
 * 
 * * each seen tag center is a timestamped variable Pose3
 * 
 * * each tag center has a prior factor, tight in (x and y) and loose in (z)
 * 
 * * each tag corner is a timestamped variable Point3
 * 
 * * each tag corner has a very tight pose-to-point factor from the tag.
 * 
 * * each tag corner is used by the robot pose projection factors
 * 
 * * robot pose value is x(t)
 * 
 * So there's nothing that really pushes the tag position to be smooth, other
 * than the prior.
 * 
 */
public class VisionSLAM {
    private static final boolean DEBUG = false;

    /**
     * Noise in the tag position varies by dimension.
     * The idea is to allow the kinds of movements that come up in
     * the "hand held tag" scenario: constrain the tag position in
     * X and Y, but not Z, and to constrain the yaw but
     * not pitch or roll. Remember GTSAM pose3 is (R, T)
     */
    static final shared_ptr<Diagonal> TAG_NOISE = Diagonal.Sigmas(
            new Vector(new double[] { 1, 1, 0.01, 0.01, 0.01, 1 }));
    /**
     * Noise in the tag-to-corner factor is very low, about 0.001 meters.
     */
    static final shared_ptr<Diagonal> CORNER_NOISE = Diagonal.Sigmas(
            new Vector3(0.001, 0.001, 0.001));
    // Try completely constrained.
    // static final shared_ptr<Constrained> CORNER_NOISE = Constrained.All(3);
    /**
     * Pixel noise is like two pixels, a little more on the edges.
     * TODO: add noise near the edges.
     */
    static final shared_ptr<Diagonal> PX_NOISE = Diagonal.Sigmas(
            new Vector2(2, 2));

    /**
     * @return A list of microsecond timestamps that need pose values, timestamps,
     *         prior factors, and between factors (if possible).
     */
    static Collection<Long> vision(
            Values m_result,
            List<Correspondence> corners,
            NonlinearFactorGraph newFactors,
            Values newValues,
            KeyTimestampMap newTimestamps) {
        if (DEBUG)
            System.out.printf("VISION tags seen: %d\n", corners.size());
        // Accumulate unique timestamps since they can be repeated.
        Set<Long> timestamps = new TreeSet<>();
        for (Correspondence correspondence : corners) {
            // every sighting gets a factor even if it's at the same time as some other
            // sighting.
            projection(correspondence, newFactors);

            // if we've seen this timestamp before, we don't need new values and priors for
            // it.
            double timestampSec = correspondence.timestampSec;
            FieldTag100 tag = correspondence.tag;
            Key tagKey = Keys.tagKey(timestampSec, tag.getID());
            if (m_result.exists(tagKey) || newValues.exists(tagKey))
                continue;

            tag(timestampSec, tag, newFactors, newValues, newTimestamps);
            corner(timestampSec, tag, newFactors, newValues, newTimestamps);
            timestamps.add((long) (timestampSec * 1e6));
        }
        return timestamps;
    }

    /**
     * Tag prior. This factor is fixed, should be added one time to each new
     * smoother.
     */
    static void tag(
            double timestampSec,
            FieldTag100 tag,
            NonlinearFactorGraph newFactors,
            Values newValues,
            KeyTimestampMap newTimestamps) {
        Key tagKey = Keys.tagKey(timestampSec, tag.getID());
        Pose3 prior = Geometry.toPose3(tag.getPose());
        newFactors.add(PriorFactor.PriorFactorPose3(tagKey, prior, TAG_NOISE));
        newValues.insert(tagKey, prior);
        newTimestamps.put(tagKey, timestampSec);
    }

    /**
     * Corner associates tag center with tag corners. These factors are fixed,
     * should be added one time to each new smoother.
     */
    static void corner(
            double timestampSec,
            FieldTag100 tag,
            NonlinearFactorGraph newFactors,
            Values newValues,
            KeyTimestampMap newTimestamps) {
        Key c0 = Keys.cornerKey(timestampSec, tag.getID(), 0);
        Key c1 = Keys.cornerKey(timestampSec, tag.getID(), 1);
        Key c2 = Keys.cornerKey(timestampSec, tag.getID(), 2);
        Key c3 = Keys.cornerKey(timestampSec, tag.getID(), 3);
        Translation3d[] corners = tag.corners();
        newValues.insert(c0, Geometry.toPoint3(corners[0]));
        newValues.insert(c1, Geometry.toPoint3(corners[1]));
        newValues.insert(c2, Geometry.toPoint3(corners[2]));
        newValues.insert(c3, Geometry.toPoint3(corners[3]));
        newTimestamps.put(c0, timestampSec);
        newTimestamps.put(c1, timestampSec);
        newTimestamps.put(c2, timestampSec);
        newTimestamps.put(c3, timestampSec);
        double H = tag.size() / 2;
        Point3 p0 = new Point3(0, -H, -H);
        Point3 p1 = new Point3(0, H, -H);
        Point3 p2 = new Point3(0, H, H);
        Point3 p3 = new Point3(0, -H, H);
        Key tagKey = Keys.tagKey(timestampSec, tag.getID());
        newFactors.add(PoseToPointFactorPose3Point3.newPoseToPointFactorPose3Point3(
                tagKey, c0, p0, CORNER_NOISE));
        newFactors.add(PoseToPointFactorPose3Point3.newPoseToPointFactorPose3Point3(
                tagKey, c1, p1, CORNER_NOISE));
        newFactors.add(PoseToPointFactorPose3Point3.newPoseToPointFactorPose3Point3(
                tagKey, c2, p2, CORNER_NOISE));
        newFactors.add(PoseToPointFactorPose3Point3.newPoseToPointFactorPose3Point3(
                tagKey, c3, p3, CORNER_NOISE));
    }

    /**
     * Projection associates universal tag corners with the timestamped robot pose.
     */
    static void projection(
            Correspondence corner,
            NonlinearFactorGraph newFactors) {
        double timestampSec = corner.timestampSec;
        // the value and timestamp for this key are created later
        Key x = Keys.poseKey(timestampSec);
        Translation2d[] measurement = corner.measurements;
        Transform3d offset = corner.offset;
        Intrinsic intrinsic = corner.intrinsic;
        Distortion distortion = corner.distortion;
        for (int i = 0; i < 4; ++i) {
            Key c = Keys.cornerKey(timestampSec, corner.tag.getID(), i);
            newFactors.add(PlanarProjectionFactor2.newPlanarProjectionFactor2(
                    x,
                    c,
                    Geometry.toPoint2(measurement[i]),
                    Geometry.toPose3(offset),
                    Geometry.toCal3DS2(intrinsic, distortion),
                    PX_NOISE));
        }
    }

}
