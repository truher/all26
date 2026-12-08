package org.team100.frc2026.robot;

import java.util.Optional;
import java.util.function.Supplier;
import java.util.stream.Stream;

import org.team100.frc2026.field.FieldConstants2026;
import org.team100.frc2026.subsystems.Conveyor;
import org.team100.frc2026.subsystems.Feeder;
import org.team100.frc2026.subsystems.Intake;
import org.team100.frc2026.subsystems.IntakeExtend;
import org.team100.frc2026.subsystems.Shooter;
import org.team100.frc2026.targeting.Targeter;
import org.team100.lib.camera.CameraVisualizer;
import org.team100.lib.camera.HandheldTag;
import org.team100.lib.camera.OrbitingCalibrationTarget;
import org.team100.lib.coherence.Takt;
import org.team100.lib.config.CurrentLimit;
import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.geometry.se2.VelocitySE2;
import org.team100.lib.indicator.Beeper;
import org.team100.lib.localization.StateEstimator;
import org.team100.lib.localization.StateEstimatorProxy;
import org.team100.lib.localization.fused.AprilTagCornerReader;
import org.team100.lib.localization.fused.FusedEstimator;
import org.team100.lib.localization.fused.NudgingVisionEstimator;
import org.team100.lib.localization.fused.OdometryEstimator;
import org.team100.lib.localization.fused.UpdatedEstimate;
import org.team100.lib.localization.gtsam.CornerReader;
import org.team100.lib.localization.gtsam.Gtsam3dStateEstimator;
import org.team100.lib.localization.gtsam.GtsamStateEstimator;
import org.team100.lib.localization.gtsam.SLAMEstimator;
import org.team100.lib.localization.map.FieldSymmetry;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.localization.simulation.GroundTruth;
import org.team100.lib.localization.simulation.SimulatedTagCornerDetector;
import org.team100.lib.localization.simulation.StateError;
import org.team100.lib.localization.visualization.AprilTagVisualizer;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.TotalCurrentLog;
import org.team100.lib.music.Player;
import org.team100.lib.music.Polyphony;
import org.team100.lib.music.Unison;
import org.team100.lib.music.commands.Play;
import org.team100.lib.sensor.gyro.Gyro;
import org.team100.lib.sensor.gyro.GyroFactory;
import org.team100.lib.state.StateSE2;
import org.team100.lib.subsystems.swerve.SwerveDriveSubsystem;
import org.team100.lib.subsystems.swerve.SwerveLocal;
import org.team100.lib.subsystems.swerve.kinodynamics.SwerveKinodynamics;
import org.team100.lib.subsystems.swerve.kinodynamics.SwerveKinodynamicsFactory;
import org.team100.lib.subsystems.swerve.module.SwerveModuleCollection;
import org.team100.lib.targeting.CachedSolution;
import org.team100.lib.targeting.ProxySolver;
import org.team100.lib.targeting.Targets;
import org.team100.lib.targeting.simulation.SimulatedTargetWriter;
import org.team100.lib.uncertainty.IsotropicNoiseSE2;
import org.team100.lib.uncertainty.NoisyPose2d;
import org.team100.lib.uncertainty.NoisyStateSE2;
import org.team100.lib.util.IterUtil;
import org.team100.lib.visualization.RobotPoseVisualization;
import org.team100.lib.visualization.SwerveHistoryVisualization;
import org.team100.lib.visualization.TrajectoryVisualization;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * This should contain all the hardware of the robot: all the subsystems etc
 * that the Binder and Auton classes may want to use.
 */
public class Machinery implements AutoCloseable {
    private final SwerveModuleCollection m_modules;
    private final GroundTruth m_groundTruth;
    private final StateEstimator m_proxyEstimator;

    public final FieldSymmetry symmetry;

    public final TrajectoryVisualization m_trajectoryViz;
    public final SwerveKinodynamics m_swerveKinodynamics;
    public final SwerveDriveSubsystem m_drive;
    private final AprilTagVisualizer m_viz;
    private final CameraVisualizer m_camviz;
    public final Beeper m_beeper;

    public final ProxySolver m_solver;
    public final CachedSolution m_cachedSolution;
    public final Targets m_targets;

    public final Shooter m_shooter;
    public final Intake m_intake;
    public final IntakeExtend m_intakeExtend;
    public final Feeder m_feeder;
    public final Conveyor m_conveyor;

    public Machinery(LoggerFactory logger, LoggerFactory fieldLogger, TotalCurrentLog currentLog) {
        LoggerFactory driveLog = logger.name("Drive");

        //
        // DRIVETRAIN
        //
        m_swerveKinodynamics = SwerveKinodynamicsFactory.get();
        m_modules = SwerveModuleCollection.get(
                driveLog,
                currentLog,
                new CurrentLimit(67.5, 52.5),
                new CurrentLimit(45, 22.5));
        Gyro gyro = GyroFactory.get(
                driveLog, m_swerveKinodynamics, m_modules);
        FieldTagMap layout = new FieldTagMap();
        symmetry = FieldSymmetry.get(
                layout.length(), layout.width(), MatchState::getAlliance);
        SwerveLocal swerveLocal = new SwerveLocal(
                driveLog, m_swerveKinodynamics, m_modules);
        AprilTagCornerReader tagReader = new AprilTagCornerReader(driveLog, layout);
        CornerReader cornerReader = new CornerReader(layout);
        OdometryEstimator odometryEstimate = new OdometryEstimator(
                driveLog,
                m_swerveKinodynamics,
                gyro.white_noise(),
                gyro.bias_noise(),
                RobotBase.isSimulation(),
                false);
        NudgingVisionEstimator visionEstimate = new NudgingVisionEstimator(driveLog);
        FusedEstimator fusedEstimate = new FusedEstimator(
                driveLog,
                Takt.get(),
                gyro::getYawNWU,
                swerveLocal::positions,
                tagReader,
                odometryEstimate,
                visionEstimate);
        GtsamStateEstimator gtsamEstimate = new GtsamStateEstimator(
                driveLog,
                Takt.get(),
                gyro::getYawNWU,
                swerveLocal::positions,
                cornerReader,
                m_swerveKinodynamics.getKinematics(),
                gyro.white_noise(),
                gyro.bias_noise());
        SLAMEstimator slamEstimate = new SLAMEstimator(
                driveLog,
                fieldLogger,
                Takt.get(),
                gyro::getYawNWU,
                swerveLocal::positions,
                cornerReader,
                m_swerveKinodynamics.getKinematics(),
                gyro.white_noise(),
                gyro.bias_noise());
        Gtsam3dStateEstimator gtsam3dEstimate = new Gtsam3dStateEstimator(
                Takt.get(),
                gyro::getYawNWU,
                swerveLocal::positions,
                cornerReader,
                m_swerveKinodynamics.getKinematics());
        m_proxyEstimator = new UpdatedEstimate(new StateEstimatorProxy(
                fusedEstimate,
                gtsamEstimate,
                slamEstimate,
                gtsam3dEstimate));
        m_drive = new SwerveDriveSubsystem(
                driveLog,
                m_proxyEstimator,
                swerveLocal);
        m_viz = new AprilTagVisualizer(fieldLogger, t -> m_drive.getState(t).state());
        new RobotPoseVisualization(fieldLogger, () -> m_drive.getState(), "robot");
        new SwerveHistoryVisualization(fieldLogger, m_drive);
        m_camviz = new CameraVisualizer();

        //
        // TARGETING
        //

        // Targeting from 2026: aim at the hub, or at the alliance zone.

        Targeter targeter = new Targeter(() -> m_drive.getState().translation());
        // TODO: clean this
        m_solver = new ProxySolver(
                range -> targeter.forRange(MatchState.getAlliance(), range));

        Supplier<Optional<Translation2d>> target = () -> {
            return FieldConstants2026.TARGET(
                    symmetry.alliance(),
                    m_drive.getState().translation());
        };

        m_cachedSolution = new CachedSolution(
                fieldLogger, m_drive::getState, target, m_solver);

        // Targeting from 2025: the cameras are looking for game pieces.

        m_targets = new Targets(driveLog, fieldLogger, 0.2, t -> m_drive.getState(t).state());

        //
        //
        // SUBSYSTEMS
        //
        m_intake = new Intake(logger, currentLog);
        m_intakeExtend = new IntakeExtend(logger, currentLog);
        m_shooter = new Shooter(logger, currentLog, m_cachedSolution::speed);
        m_feeder = new Feeder(logger, currentLog, m_shooter);
        m_conveyor = new Conveyor(logger, currentLog);

        //
        // VISUALIZATIONS
        //
        m_trajectoryViz = new TrajectoryVisualization(fieldLogger);

        //
        // INDICATOR
        //
        // Beeper makes beeps to warn about testing.
        m_beeper = new Beeper(m_drive);

        //
        // SIMULATION
        //
        if (RobotBase.isSimulation()) {
            m_groundTruth = new GroundTruth(m_swerveKinodynamics, m_modules);
            new RobotPoseVisualization(fieldLogger, m_groundTruth::get, "ground truth");
            HandheldTag handheldTag = new HandheldTag();
            OrbitingCalibrationTarget orbiting = new OrbitingCalibrationTarget(m_groundTruth::get);
            Supplier<Iterable<FieldTag100>> alltags = () -> {
                if (Experiments.INSTANCE.enabled(Experiment.SimulateHandheldTag)) {
                    return handheldTag.get();
                }
                return IterUtil.concat(layout.all(), orbiting.get());
            };
            SimulatedTagCornerDetector.get(alltags, m_groundTruth::get);
            SimulatedTargetWriter.get(symmetry, m_groundTruth::get);
            new StateError(logger, m_groundTruth::get, () -> m_drive.getState(Takt.get()));
        } else {
            m_groundTruth = null;
        }

        //
        // EXPERIMENT OVERRIDES
        //
        // Without cameras, this should always be on.
        // Experiments.INSTANCE.override(Experiment.PerfectGyro, true);

    }

    /**
     * Purge the history and assert the given pose as the current estimate, with
     * high variance, so that the robot immediately listens to the cameras to get a
     * new pose.
     */
    public void resetPose(Pose2d p) {
        resetPose(new NoisyPose2d(p, IsotropicNoiseSE2.high()));
    }

    /**
     * Purge the history and assert the given pose as the current estimate.
     */
    public void resetPose(NoisyPose2d p) {
        StateSE2 state = new StateSE2(p.pose(), VelocitySE2.ZERO);
        m_drive.reset(Takt.get(), new NoisyStateSE2(state, p.noise()));
        // also reset the ground truth, otherwise the cameras retain the old pose
        if (m_groundTruth != null)
            m_groundTruth.resetPose(state);
    }

    /** Erase the pose history, use high variance for pose estimate. */
    public Command disorient() {
        return Commands.runOnce(() -> {
            Pose2d p = m_drive.getState().pose();
            System.out.printf("*** DISORIENT: %s\n", p);
            resetPose(p);
        }, m_drive);
    }

    /** Force the pose to the origin. FOR TEST ONLY! */
    public Command zeroPose() {
        return Commands.runOnce(() -> {
            Pose2d p = new Pose2d();
            System.out.printf("*** ZERO POSE\n");
            resetPose(p);
        }, m_drive);
    }

    /**
     * Nudge the rotation towards zero, like a camera would do.
     * The "nudge" in this case is quite firm.
     */
    public Command zeroRotation() {
        return Commands.runOnce(() -> {
            Translation2d t = m_drive.getState().pose().getTranslation();
            Pose2d p = new Pose2d(t, Rotation2d.ZERO);
            // no influence over cartesian variance
            // a strong claim about rotation variance
            IsotropicNoiseSE2 noise = IsotropicNoiseSE2.fromStdDev(10, 0.001);
            NoisyPose2d np = new NoisyPose2d(p, noise);
            System.out.printf("*** ZERO ROTATION: %s\n", np);
            resetPose(np);
        }, m_drive);
    }

    public Command play() {
        // six
        Unison voice1 = new Unison(
                Stream.concat(
                        m_feeder.players().stream(),
                        m_shooter.players().stream()).toArray(Player[]::new));
        // six
        Unison voice2 = new Unison(
                Stream.concat(
                        Stream.concat(
                                m_conveyor.players().stream(),
                                m_intake.players().stream()),
                        m_intakeExtend.players().stream()).toArray(Player[]::new));
        // eight
        Unison voice3 = new Unison(
                m_drive.players().toArray(Player[]::new));
        Polyphony allVoices = new Polyphony(voice1, voice2, voice3);
        return new Play("jupiter.mid", 1.0, allVoices);
    }

    /**
     * Keeps the tests from conflicting via the use of simulated HAL ports.
     */
    @Override
    public void close() {
        m_modules.close();
        m_solver.close();
        m_proxyEstimator.close();
        m_drive.close();
        m_viz.close();
        m_camviz.close();
    }

}
