package org.team100.lib.localization.gtsam;

import java.util.List;
import java.util.Map;
import java.util.function.Supplier;

import org.team100.lib.geometry.se2.VelocitySE2;
import org.team100.lib.localization.ImmutableSwerveHistory;
import org.team100.lib.localization.OdoGyroMeasurement;
import org.team100.lib.localization.StateEstimator;
import org.team100.lib.state.StateSE2;
import org.team100.lib.subsystems.swerve.kinodynamics.SwerveDriveKinematics100;
import org.team100.lib.subsystems.swerve.module.state.SwerveModulePositions;
import org.team100.lib.uncertainty.IsotropicNoiseSE2;
import org.team100.lib.uncertainty.NoisyStateSE2;
import org.team100.lib.util.DiscreteTimeInterpolatableBuffer100;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import gtsam.BatchFixedLagSmoother;
import gtsam.FixedLagSmoother;
import gtsam.IndeterminateSystemException;
import gtsam.Key;
import gtsam.LevenbergMarquardtParams;
import gtsam.NonlinearFactorGraph;
import gtsam.Pose2;
import gtsam.Values;

/**
 * Fixed landmarks, fixed offset, solving for robot position in SE(3), and then
 * projecting into SE(2).
 * 
 * The idea is to address issues the planar solver has when vision input is
 * infeasible, e.g. in hand-held cases. In that case, there aren't enough
 * degrees of freedom to solve anything at all. Using the full SE(3) space means
 * that there is always a solution for a single tag.
 */
public class Gtsam3dStateEstimator implements StateEstimator {
    private static final boolean DEBUG = false;
    private static final double LAG_SECONDS = 0.2;
    private static final long LAG_US = (long) (LAG_SECONDS * 1e6);

    private final Supplier<Rotation2d> m_gyro;
    private final Supplier<SwerveModulePositions> m_positions;
    private final CornerSource m_vision;
    private final SwerveDriveKinematics100 m_kinematics;
    private final DiscreteTimeInterpolatableBuffer100<OdoGyroMeasurement> m_measurements;

    // these are not final because reset() makes new ones.
    private BatchFixedLagSmoother m_smoother;
    private NonlinearFactorGraph m_newFactors;
    private Values m_newValues;
    /** key is Key, "X(timestamp in us)", value is timestamp in seconds */
    private FixedLagSmoother.KeyTimestampMap m_newTimestamps;
    private Values m_result;

    public Gtsam3dStateEstimator(
            double initialTimestampSec,
            Supplier<Rotation2d> gyro,
            Supplier<SwerveModulePositions> positions,
            CornerSource vision,
            SwerveDriveKinematics100 kinematics) {
        m_gyro = gyro;
        m_positions = positions;
        m_vision = vision;
        m_kinematics = kinematics;

        OdoGyroMeasurement initialMeasurement = new OdoGyroMeasurement(
                m_gyro.get(), positions.get());
        m_measurements = new DiscreteTimeInterpolatableBuffer100<>(
                LAG_US, (long) (initialTimestampSec * 1e6), initialMeasurement);

        reset(0, new NoisyStateSE2(
                new StateSE2(Pose2d.ZERO, VelocitySE2.ZERO),
                IsotropicNoiseSE2.high()));
    }

    @Override
    public ImmutableSwerveHistory update(double timestamp) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'update'");
    }

    @Override
    public NoisyStateSE2 getState(double timestampS) {
        return immutableCopy().get(timestampS);
    }

    @Override
    public void reset(double timestamp, NoisyStateSE2 state) {
        if (DEBUG)
            System.out.printf("#### GtsamStateEstimator.reset() %f\n", timestamp);
        // Truncate the input queue.
        m_vision.truncate();
        m_measurements.reset(
                (long) (timestamp * 1e6),
                new OdoGyroMeasurement(
                        m_gyro.get(),
                        m_positions.get()));

        // forget everything
        // the lag in seconds is compared to the max of the timestamp key map.
        m_smoother = new BatchFixedLagSmoother(
                LAG_SECONDS, new LevenbergMarquardtParams());
        m_result = new Values();
        m_newFactors = new NonlinearFactorGraph();
        m_newValues = new Values();
        m_newTimestamps = new FixedLagSmoother.KeyTimestampMap();

        Key x0 = Keys.poseKey(timestamp);
        Key b0 = Keys.biasKey(timestamp);

        Pose2d pose2dPrior = state.pose();
        Pose2 posePrior = Geometry.toPose2(pose2dPrior);

        //
        Priors.posePrior(m_newFactors, x0, posePrior);
        m_newValues.insert(x0, posePrior);
        m_newTimestamps.put(x0, timestamp);

        //
        Priors.biasPrior(m_newFactors, b0, 0.0);
        m_newValues.insert(b0, 0);
        m_newTimestamps.put(b0, timestamp);

        try {
            m_smoother.update(m_newFactors, m_newValues, m_newTimestamps);
        } catch (IndeterminateSystemException e) {
            // this should never happen.
        }

        m_result = m_smoother.calculateEstimate();
        m_newFactors.resize(0);
        m_newValues.clear();
        m_newTimestamps.clear();
    }

    @Override
    public Map<Double, NoisyStateSE2> all() {
        return immutableCopy().all();
    }

    @Override
    public void close() {
    }

    public ImmutableSwerveHistory immutableCopy() {
        try {

            // ***********************************
            // ***********************************
            // ***********************************
            // ***********************************
            // ***********************************
            // ***********************************

        } catch (IndeterminateSystemException e) {
            System.out.printf("*** WARNING: IndeterminateSystemException %s", e);
        }

        // This should never happen.
        System.out.println("*** WARNING: using empty history ***");
        NoisyStateSE2 state = new NoisyStateSE2(new StateSE2(), IsotropicNoiseSE2.high());
        return ImmutableSwerveHistory.fromStates(
                List.of(Map.entry(0.0, state)),
                LAG_SECONDS);
    }

}
