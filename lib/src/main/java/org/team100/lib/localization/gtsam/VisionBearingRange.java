package org.team100.lib.localization.gtsam;

import org.team100.lib.camera.Distortion;
import org.team100.lib.camera.Intrinsic;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

import gtsam.BearingRangeFactorPose2Point2;
import gtsam.FixedLagSmoother.KeyTimestampMap;
import gtsam.Key;
import gtsam.NonlinearFactorGraph;
import gtsam.Values;
import gtsam.Vector;
import gtsam.shared_ptr;
import gtsam.noiseModel.Diagonal;


public class VisionBearingRange {

    /**
     * the bearing range noise dimension is the sum of the dimensions of the
     * components pose2 (3) and point2 (2) = 5
     */
    static final shared_ptr<Diagonal> NOISE = Diagonal.Sigmas(
        new Vector(new double[] { 1, 1, 1, 1, 1 }));

    static void bearingRange(
            Correspondence pair,
            NonlinearFactorGraph newFactors,
            Values newValues,
            KeyTimestampMap newTimestamps) {
        double timestamp = pair.timestamp;
        Key x = Keys.poseKey(timestamp);
        Translation3d landmark = pair.landmark;
        Translation2d measurement = pair.measurement;
        // z axis is pointing down the bore, x to the right.
        Transform3d offset = pair.offset;
        Intrinsic intrinsic = pair.intrinsic;
        Distortion distortion = pair.distortion;

        newFactors.add(BearingRangeFactorPose2Point2.newBearingRangeFactorPose2Point2(

        ));

    }

}
