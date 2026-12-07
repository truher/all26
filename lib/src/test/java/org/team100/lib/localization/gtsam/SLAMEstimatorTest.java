package org.team100.lib.localization.gtsam;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import java.util.Map;
import java.util.Optional;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Distortion;
import org.team100.lib.camera.Intrinsic;
import org.team100.lib.camera.Offset;
import org.team100.lib.geometry.se2.VelocitySE2;
import org.team100.lib.localization.ImmutableSwerveHistory;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.TestLoggerFactory;
import org.team100.lib.logging.primitive.TestPrimitiveLogger;
import org.team100.lib.state.StateSE2;
import org.team100.lib.subsystems.swerve.kinodynamics.SwerveKinodynamics;
import org.team100.lib.subsystems.swerve.kinodynamics.SwerveKinodynamicsFactory;
import org.team100.lib.subsystems.swerve.module.state.SwerveModulePosition100;
import org.team100.lib.subsystems.swerve.module.state.SwerveModulePositions;
import org.team100.lib.testing.TestUtil;
import org.team100.lib.uncertainty.IsotropicNoiseSE2;
import org.team100.lib.uncertainty.NoisyStateSE2;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.util.Nat;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

import gtsam.Key;
import gtsam.Matrix;
import gtsam.PlanarProjectionFactor1;
import gtsam.Pose2;
import gtsam.Values;
import gtsam.Vector2;
import gtsam.shared_ptr;
import gtsam.noiseModel.Diagonal;

public class SLAMEstimatorTest {

    private static final boolean DEBUG = false;

    private static final LoggerFactory log = new TestLoggerFactory(new TestPrimitiveLogger());

    private static final SwerveKinodynamics kinodynamics = SwerveKinodynamicsFactory.forRealisticTest();

    @BeforeAll
    static void tunable() {
        // Stop the TunableRegistry complaining about a missing backend.
        TunableRegistry.registerBackend("", new MockTunableBackend());
    }

    private Rotation2d yaw;
    private SwerveModulePositions positions;
    private List<Correspondence> vision;

    class Source implements CornerSource {

        @Override
        public List<Correspondence> read() {
            return vision;
        }

        @Override
        public void truncate() {
        }

    }

    @Test
    void test0() {
        yaw = Rotation2d.ZERO;
        positions = SwerveModulePositions.ZERO;
        vision = List.of();
        SLAMEstimator estimator = new SLAMEstimator(
                log,
                new FieldTagMap(),
                0,
                () -> yaw,
                () -> positions,
                new Source(),
                kinodynamics.getKinematics(),
                1e-4,
                3e-5);
        // this update does nothing since the estimator already contains a value for 0.
        ImmutableSwerveHistory h = estimator.update(0.00);
        NoisyStateSE2 state = h.get(0.00);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity());
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(10, 10), state.noise());
        if (DEBUG)
            estimator.dump();
    }

    @Test
    void test0a() {
        yaw = Rotation2d.ZERO;
        positions = SwerveModulePositions.ZERO;
        vision = List.of();
        SLAMEstimator estimator = new SLAMEstimator(
                log,
                new FieldTagMap(),
                0,
                () -> yaw,
                () -> positions,
                new Source(),
                kinodynamics.getKinematics(),
                1e-4,
                3e-5);
        // this update does nothing since the estimator already contains a value for 0.
        ImmutableSwerveHistory h = estimator.update(0.01);
        NoisyStateSE2 state = h.get(0.00);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity());
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(10, 10), state.noise());
        if (DEBUG)
            estimator.dump();
    }

    @Test
    void test1() {
        yaw = Rotation2d.ZERO;
        positions = SwerveModulePositions.ZERO;
        vision = List.of();
        SLAMEstimator estimator = new SLAMEstimator(
                log,
                new FieldTagMap(),
                0,
                () -> yaw,
                () -> positions,
                new Source(),
                kinodynamics.getKinematics(),
                1e-4,
                3e-5);
        // explicit reset
        estimator.reset(0,
                new NoisyStateSE2(
                        new StateSE2(Pose2d.ZERO, VelocitySE2.ZERO),
                        IsotropicNoiseSE2.high()));
        ImmutableSwerveHistory h = estimator.immutableCopy();
        NoisyStateSE2 state = h.get(0.00);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity());
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(10, 10), state.noise());
        if (DEBUG)
            estimator.dump();
    }

    @Test
    void test2() {
        yaw = Rotation2d.ZERO;
        positions = SwerveModulePositions.ZERO;
        vision = List.of();
        SLAMEstimator estimator = new SLAMEstimator(
                log,
                new FieldTagMap(),
                0,
                () -> yaw,
                () -> positions,
                new Source(),
                kinodynamics.getKinematics(),
                1e-4,
                3e-5);
        // explicit reset
        estimator.reset(0,
                new NoisyStateSE2(
                        new StateSE2(Pose2d.ZERO, VelocitySE2.ZERO),
                        IsotropicNoiseSE2.high()));
        // verify the state we just set
        ImmutableSwerveHistory h = estimator.immutableCopy();
        NoisyStateSE2 state = h.get(0.00);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity());
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(10, 10), state.noise());

        // update with motion
        positions = new SwerveModulePositions(
                new SwerveModulePosition100(0.02, Optional.of(Rotation2d.ZERO)),
                new SwerveModulePosition100(0.02, Optional.of(Rotation2d.ZERO)),
                new SwerveModulePosition100(0.02, Optional.of(Rotation2d.ZERO)),
                new SwerveModulePosition100(0.02, Optional.of(Rotation2d.ZERO)));
        h = estimator.update(0.02);

        // verify the first state hasn't changed
        state = h.get(0.00);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity());
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(10, 10), state.noise());

        // verify the new state, note 0.02 movement in 0.02 sec => 1 m/s
        // note wider tolerances here. i think this is because there's no tight
        // absolute factor (e.g. vision, prior), so the solver sees the variation
        // as ok.
        state = h.get(0.02);
        TestUtil.verify(new Pose2d(0.02, 0.000, new Rotation2d(0.0)), state.pose(), 0.02);
        TestUtil.verify(new VelocitySE2(1, 0, 0), state.velocity(), 0.5);
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(10, 10), state.noise(), 0.002);
        if (DEBUG)
            estimator.dump();
    }

    @Test
    void test3() {
        yaw = Rotation2d.ZERO;
        positions = SwerveModulePositions.ZERO;
        vision = List.of();

        // add vision input consistent with pose at (0,0,0).
        Translation3d[] landmark = new Translation3d[] {
                new Translation3d(1, 0.1, -0.1),
                new Translation3d(1, -0.1, -0.1),
                new Translation3d(1, -0.1, 0.1),
                new Translation3d(1, 0.1, 0.1) };
        Translation2d[] measurement = new Translation2d[] {
                new Translation2d(180, 220),
                new Translation2d(220, 220),
                new Translation2d(220, 180),
                new Translation2d(180, 180) };
        FieldTag100 tag = new FieldTag100(
                0,
                0.2,
                new Pose3d(1, 0, 0, new Rotation3d(0, 0, Math.PI)),
                landmark);

        // Put the tag in the map so that we'll find it later.
        FieldTagMap map = new FieldTagMap(Map.of(0, tag), 1, 1);
        SLAMEstimator estimator = new SLAMEstimator(
                log,
                map,
                0,
                () -> yaw,
                () -> positions,
                new Source(),
                kinodynamics.getKinematics(),
                1e-4,
                3e-5);
        estimator.reset(0,
                new NoisyStateSE2(
                        new StateSE2(Pose2d.ZERO, VelocitySE2.ZERO),
                        IsotropicNoiseSE2.high()));
        ImmutableSwerveHistory h = estimator.immutableCopy();
        NoisyStateSE2 state = h.get(0.00);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity());
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(10, 10), state.noise());

        // vision lags more than one update period, so do one odometry update first.
        h = estimator.update(0.02);
        state = h.get(0.00);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity());
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(10, 10), state.noise());
        state = h.get(0.02);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity(), 0.005);
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(10, 10), state.noise());

        Intrinsic intrinsic = new Intrinsic(new double[][] { //
                { 200.0, 0.0, 200.0 }, //
                { 0.0, 200.0, 200.0 }, //
                { 0.0, 0.0, 1.0 } });
        // from x-fwd to z-bore x-right
        Transform3d offset = Offset.FIX;
        vision = List.of(new Correspondence(
                0.01,
                tag,
                landmark,
                measurement,
                offset,
                intrinsic,
                Distortion.DEFAULT));
        // this update should collect the vision input and interpolate.
        h = estimator.update(0.04);
        state = h.get(0.00);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity());
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(0.270, 0.499), state.noise());
        state = h.get(0.01);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity(), 0.01);
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(0.270, 0.499), state.noise());
        state = h.get(0.02);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity(), 0.01);
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(0.270, 0.499), state.noise());
        state = h.get(0.04);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity(), 0.01);
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(0.270, 0.499), state.noise());

        if (DEBUG)
            estimator.dump();

        Map<Double, NoisyStateSE2> all = estimator.all();
        if (DEBUG)
            System.out.printf("all size %d\n", all.size());
        for (Map.Entry<Double, NoisyStateSE2> s : all.entrySet()) {
            if (DEBUG)
                System.out.printf("%f %s\n", s.getKey(), s.getValue());
        }
    }

    @Test
    void test4() {
        yaw = Rotation2d.ZERO;
        positions = SwerveModulePositions.ZERO;
        vision = List.of();

        // add vision input that is not consistent with pose at (0,0,0).
        Translation3d[] landmark = new Translation3d[] {
                new Translation3d(1, 0.1, -0.1),
                new Translation3d(1, -0.1, -0.1),
                new Translation3d(1, -0.1, 0.1),
                new Translation3d(1, 0.1, 0.1) };
        // note the "x" dimension; this indicates the robot is +y from the origin
        Translation2d[] measurement = new Translation2d[] {
                new Translation2d(280, 220),
                new Translation2d(320, 220),
                new Translation2d(320, 180),
                new Translation2d(280, 180) };
        FieldTag100 tag = new FieldTag100(
                0,
                0.2,
                new Pose3d(1, 0, 0, new Rotation3d(0, 0, Math.PI)),
                landmark);

        FieldTagMap map = new FieldTagMap(Map.of(0, tag), 1, 1);
        SLAMEstimator estimator = new SLAMEstimator(
                log,
                map,
                0,
                () -> yaw,
                () -> positions,
                new Source(),
                kinodynamics.getKinematics(),
                1e-4,
                3e-5);
        estimator.reset(0,
                new NoisyStateSE2(
                        new StateSE2(Pose2d.ZERO, VelocitySE2.ZERO),
                        IsotropicNoiseSE2.high()));
        ImmutableSwerveHistory h = estimator.immutableCopy();
        NoisyStateSE2 state = h.get(0.00);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity());
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(10, 10), state.noise());

        // vision lags more than one update period, so do one odometry update first.
        h = estimator.update(0.02);
        state = h.get(0.00);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity());
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(10, 10), state.noise());
        state = h.get(0.02);
        TestUtil.verify(new Pose2d(0, 0, Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity(), 0.005);
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(10, 10), state.noise());

        Intrinsic intrinsic = new Intrinsic(new double[][] { //
                { 200.0, 0.0, 200.0 }, //
                { 0.0, 200.0, 200.0 }, //
                { 0.0, 0.0, 1.0 } });
        // from x-fwd to z-bore x-right
        Transform3d offset = Offset.FIX;
        vision = List.of(new Correspondence(
                0.01,
                tag,
                landmark,
                measurement,
                offset,
                intrinsic,
                Distortion.DEFAULT));

        h = estimator.update(0.04);

        state = h.get(0.00);
        TestUtil.verify(new Pose2d(0, 0.5,  Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0, 0, 0), state.velocity());
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(0.116, 0.136), state.noise());
        state = h.get(0.01);
        TestUtil.verify(new Pose2d(0, 0.5,  Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0.000, 0.000, 0.000), state.velocity(), 0.008);
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(0.116, 0.136), state.noise());
        state = h.get(0.02);
        TestUtil.verify(new Pose2d(0, 0.5,  Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0.000, 0.000, 0.000), state.velocity(), 0.008);
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(0.116, 0.136), state.noise());
        state = h.get(0.04);
        TestUtil.verify(new Pose2d(0, 0.5,  Rotation2d.ZERO), state.pose());
        TestUtil.verify(new VelocitySE2(0.000, 0.000, 0.000), state.velocity(), 0.008);
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(0.116, 0.136), state.noise());
        if (DEBUG)
            estimator.dump();

        Map<Double, NoisyStateSE2> all = estimator.all();
        if (DEBUG)
            System.out.printf("all size %d\n", all.size());
        for (Map.Entry<Double, NoisyStateSE2> s : all.entrySet()) {
            if (DEBUG)
                System.out.printf("%f %s\n", s.getKey(), s.getValue());
        }
    }

    @Test
    void testVision() {
        Key x = Key.X(0);
        Translation3d landmark = new Translation3d(1, 0, 0);
        // note vision signal here does not match the pose
        Translation2d measurement = new Translation2d(300, 200);
        // this is a GTSAM offset
        Transform3d offset = new Transform3d(
                new Translation3d(),
                new Rotation3d(MatBuilder.fill(Nat.N3(), Nat.N3(), //
                        0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0)));
        Intrinsic intrinsic = new Intrinsic(new double[][] { //
                { 200.0, 0.0, 200.0 }, //
                { 0.0, 200.0, 200.0 }, //
                { 0.0, 0.0, 1.0 } });
        shared_ptr<Diagonal> PX_NOISE = Diagonal.Sigmas(new Vector2(2, 2));

        shared_ptr<PlanarProjectionFactor1> ptr = PlanarProjectionFactor1.newPlanarProjectionFactor1(
                x,
                Geometry.toPoint3(landmark),
                Geometry.toPoint2(measurement),
                Geometry.toPose3(offset),
                Geometry.toCal3DS2(intrinsic, Distortion.DEFAULT),
                PX_NOISE);

        Pose2 pose = new Pose2();
        Matrix H = new Matrix();

        PlanarProjectionFactor1 factor = ptr.get();
        Vector2 err1 = factor.evaluateError(pose, H);
        // significant error
        assertEquals(-100, err1.at(0), 0.001);
        assertEquals(0, err1.at(1), 0.001);

        Values v = new Values();
        v.insert(x, new Pose2());
        double err2 = factor.error(v);
        // significant error
        assertEquals(1250, err2, 0.001);
    }

}
