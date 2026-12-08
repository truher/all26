package org.team100.lib.localization.gtsam;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;

import gtsam.BatchFixedLagSmoother;
import gtsam.FixedLagSmoother;
import gtsam.FixedLagSmoother.KeyTimestampMap;
import gtsam.FixedLagSmoother.Result;
import gtsam.IndeterminateSystemException;
import gtsam.Key;
import gtsam.LevenbergMarquardtParams;
import gtsam.NonlinearFactorGraph;
import gtsam.Pose3;
import gtsam.PriorFactor;
import gtsam.Values;
import gtsam.Values.ValuesKeyAlreadyExists;
import gtsam.Vector;
import gtsam.shared_ptr;
import gtsam.noiseModel.Diagonal;

public class GtsamTest {

    /** try adding an old value to the smoother. */
    @Test
    void testDuplicates1() {
        LevenbergMarquardtParams params = new LevenbergMarquardtParams();
        BatchFixedLagSmoother m_smoother = new BatchFixedLagSmoother(1, params);
        NonlinearFactorGraph newFactors = new NonlinearFactorGraph();
        Values newValues = new Values();
        KeyTimestampMap newTimestamps = new FixedLagSmoother.KeyTimestampMap();
        shared_ptr<Diagonal> noise = Diagonal.Sigmas(
                new Vector(new double[] { 1, 1, 0.01, 0.01, 0.01, 1 }));
        double timestampSec = 0;

        Key tagKey = Keys.tagKey(timestampSec, 0);
        Pose3 prior = Geometry.toPose3(new Pose3d());

        newFactors.add(PriorFactor.PriorFactorPose3(tagKey, prior, noise));
        newValues.insert(tagKey, prior);
        newTimestamps.put(tagKey, timestampSec);

        Result stats = m_smoother.update(newFactors, newValues, newTimestamps);
        // there's nothing to do
        assertEquals(0, stats.getIterations());
        Values result = m_smoother.calculateEstimate();
        // just one result
        assertEquals(1, result.size());
        Pose3 p = result.atPose3(tagKey);
        assertEquals(0, p.translation().x(), 1e-3);
        assertEquals(0, p.translation().y(), 1e-3);
        assertEquals(0, p.translation().z(), 1e-3);
        assertEquals(0, p.rotation().roll(), 1e-3);
        assertEquals(0, p.rotation().pitch(), 1e-3);
        assertEquals(0, p.rotation().yaw(), 1e-3);

        newFactors.resize(0);
        newValues.clear();
        newTimestamps.clear();

        // now add the same thing again
        newFactors.add(PriorFactor.PriorFactorPose3(tagKey, prior, noise));
        newValues.insert(tagKey, prior);
        newTimestamps.put(tagKey, timestampSec);

        // duplicate value throws (this is the wrong exception class).
        assertThrows(
                IndeterminateSystemException.class,
                () -> m_smoother.update(newFactors, newValues, newTimestamps));
    }

    /** Same as above but with deduped values */
    @Test
    void testDuplicates1a() {
        LevenbergMarquardtParams params = new LevenbergMarquardtParams();
        BatchFixedLagSmoother m_smoother = new BatchFixedLagSmoother(1, params);
        NonlinearFactorGraph newFactors = new NonlinearFactorGraph();
        Values newValues = new Values();
        KeyTimestampMap newTimestamps = new FixedLagSmoother.KeyTimestampMap();
        shared_ptr<Diagonal> noise = Diagonal.Sigmas(
                new Vector(new double[] { 1, 1, 0.01, 0.01, 0.01, 1 }));
        double timestampSec = 0;

        Key tagKey = Keys.tagKey(timestampSec, 0);
        Pose3 prior = Geometry.toPose3(new Pose3d());

        newFactors.add(PriorFactor.PriorFactorPose3(tagKey, prior, noise));
        newValues.insert(tagKey, prior);
        newTimestamps.put(tagKey, timestampSec);

        Result stats = m_smoother.update(newFactors, newValues, newTimestamps);
        // there's nothing to do
        assertEquals(0, stats.getIterations());
        Values result = m_smoother.calculateEstimate();
        // just one result
        assertEquals(1, result.size());
        Pose3 p = result.atPose3(tagKey);
        assertEquals(0, p.translation().x(), 1e-3);
        assertEquals(0, p.translation().y(), 1e-3);
        assertEquals(0, p.translation().z(), 1e-3);
        assertEquals(0, p.rotation().roll(), 1e-3);
        assertEquals(0, p.rotation().pitch(), 1e-3);
        assertEquals(0, p.rotation().yaw(), 1e-3);

        newFactors.resize(0);
        newValues.clear();
        newTimestamps.clear();
        newFactors.add(PriorFactor.PriorFactorPose3(tagKey, prior, noise));
        newTimestamps.put(tagKey, timestampSec);

        assertDoesNotThrow(
                () -> m_smoother.update(newFactors, newValues, newTimestamps));
    }

    /** try adding an old value to the smoother. */
    @Test
    void testDuplicates2() {
        LevenbergMarquardtParams params = new LevenbergMarquardtParams();
        BatchFixedLagSmoother m_smoother = new BatchFixedLagSmoother(1, params);
        NonlinearFactorGraph newFactors = new NonlinearFactorGraph();
        Values newValues = new Values();
        KeyTimestampMap newTimestamps = new FixedLagSmoother.KeyTimestampMap();
        shared_ptr<Diagonal> noise = Diagonal.Sigmas(
                new Vector(new double[] { 1, 1, 0.01, 0.01, 0.01, 1 }));
        double timestampSec = 0;

        Key tagKey = Keys.tagKey(timestampSec, 0);
        Pose3 prior = Geometry.toPose3(new Pose3d());

        newFactors.add(PriorFactor.PriorFactorPose3(tagKey, prior, noise));
        newValues.insert(tagKey, prior);
        newTimestamps.put(tagKey, timestampSec);

        Result stats = m_smoother.update(newFactors, newValues, newTimestamps);
        // there's nothing to do
        assertEquals(0, stats.getIterations());
        Values result = m_smoother.calculateEstimate();
        // just one result
        assertEquals(1, result.size());
        Pose3 p = result.atPose3(tagKey);
        assertEquals(0, p.translation().x(), 1e-3);
        assertEquals(0, p.translation().y(), 1e-3);
        assertEquals(0, p.translation().z(), 1e-3);
        assertEquals(0, p.rotation().roll(), 1e-3);
        assertEquals(0, p.rotation().pitch(), 1e-3);
        assertEquals(0, p.rotation().yaw(), 1e-3);

        newFactors.resize(0);
        newValues.clear();
        newTimestamps.clear();

        // check against the result
        if (!result.exists(tagKey)) {
            newFactors.add(PriorFactor.PriorFactorPose3(tagKey, prior, noise));
            newValues.insert(tagKey, prior);
            newTimestamps.put(tagKey, timestampSec);
        }
        // now it's fine
        assertDoesNotThrow(
                () -> m_smoother.update(newFactors, newValues, newTimestamps));
    }

    @Test
    void testDuplicates3() {
        NonlinearFactorGraph newFactors = new NonlinearFactorGraph();
        Values newValues = new Values();
        KeyTimestampMap newTimestamps = new FixedLagSmoother.KeyTimestampMap();
        shared_ptr<Diagonal> noise = Diagonal.Sigmas(
                new Vector(new double[] { 1, 1, 0.01, 0.01, 0.01, 1 }));
        double timestampSec = 0;

        Key tagKey = Keys.tagKey(timestampSec, 0);
        Pose3 prior = Geometry.toPose3(new Pose3d());

        // ok for factors
        newFactors.add(PriorFactor.PriorFactorPose3(tagKey, prior, noise));
        newFactors.add(PriorFactor.PriorFactorPose3(tagKey, prior, noise));

        // ok for timestamps
        newTimestamps.put(tagKey, timestampSec);
        newTimestamps.put(tagKey, timestampSec);

        // not ok for values.
        newValues.insert(tagKey, prior);
        assertThrows(
                ValuesKeyAlreadyExists.class,
                () -> newValues.insert(tagKey, prior));

    }

}
