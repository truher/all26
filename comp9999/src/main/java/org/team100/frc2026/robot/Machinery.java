package org.team100.frc2026.robot;

import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;

import org.team100.frc2026.field.FieldConstants2026;
import org.team100.frc2026.targeting.Targeter;
import org.team100.lib.camera.CameraVisualizer;
import org.team100.lib.camera.OrbitingCalibrationTarget;
import org.team100.lib.coherence.Takt;
import org.team100.lib.config.CurrentLimit;
import org.team100.lib.config.Friction;
import org.team100.lib.config.PIDConstants;
import org.team100.lib.dynamics.p.PDynamics;
import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.geometry.se2.VelocitySE2;
import org.team100.lib.indicator.Beeper;
import org.team100.lib.localization.fused.BlipReader;
import org.team100.lib.localization.fused.FusedEstimator;
import org.team100.lib.localization.fused.NudgingVisionEstimator;
import org.team100.lib.localization.fused.OdometryEstimator;
import org.team100.lib.localization.map.FieldSymmetry;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.localization.simulation.BlipSimulator;
import org.team100.lib.localization.simulation.GroundTruth;
import org.team100.lib.localization.simulation.HandheldBlipSimulator;
import org.team100.lib.localization.simulation.StateError;
import org.team100.lib.localization.visualization.AprilTagVisualizer;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.TotalCurrentLog;
import org.team100.lib.motor.MotorPhase;
import org.team100.lib.motor.NeutralMode100;
import org.team100.lib.music.Player;
import org.team100.lib.music.Polyphony;
import org.team100.lib.music.Unison;
import org.team100.lib.music.commands.Play;
import org.team100.lib.profile.r1.AccelLimitedVelocityProfileR1;
import org.team100.lib.profile.r1.VelocityProfileR1;
import org.team100.lib.reference.r1.VelocityProfileReferenceR1;
import org.team100.lib.reference.r1.VelocityReferenceR1;
import org.team100.lib.sensor.gyro.Gyro;
import org.team100.lib.sensor.gyro.GyroFactory;
import org.team100.lib.state.StateSE2;
import org.team100.lib.subsystems.r1.DualRollerSubsystem;
import org.team100.lib.subsystems.swerve.SwerveDriveSubsystem;
import org.team100.lib.subsystems.swerve.SwerveLocal;
import org.team100.lib.subsystems.swerve.kinodynamics.SwerveKinodynamics;
import org.team100.lib.subsystems.swerve.kinodynamics.SwerveKinodynamicsFactory;
import org.team100.lib.subsystems.swerve.module.SwerveModuleCollection;
import org.team100.lib.subsystems.swerve.module.SwerveModulesComp9999;
import org.team100.lib.subsystems.swerve.module.SwerveModulesSim;
import org.team100.lib.targeting.CachedSolution;
import org.team100.lib.targeting.ProxySolver;
import org.team100.lib.targeting.Targets;
import org.team100.lib.targeting.simulation.SimulatedTargetWriter;
import org.team100.lib.uncertainty.IsotropicNoiseSE2;
import org.team100.lib.uncertainty.NoisyPose2d;
import org.team100.lib.uncertainty.NoisyStateSE2;
import org.team100.lib.util.CanId;
import org.team100.lib.util.IterUtil;
import org.team100.lib.visualization.RobotPoseVisualization;
import org.team100.lib.visualization.SwerveHistoryVisualization;
import org.team100.lib.visualization.TrajectoryVisualization;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * This should contain all the hardware of the robot: all the subsystems etc
 * that the Binder and Auton classes may want to use.
 */
public class Machinery {
    private final SwerveModuleCollection m_modules;
    private final GroundTruth m_groundTruth;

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

    public final DualRollerSubsystem m_subsystem;

    public Machinery(LoggerFactory logger, LoggerFactory fieldLogger, TotalCurrentLog currentLog) {
        LoggerFactory driveLog = logger.name("Drive");

        ////////////////////////////////////////////
        //
        // DRIVETRAIN
        //
        m_swerveKinodynamics = SwerveKinodynamicsFactory.get();
        m_modules = RobotBase.isReal() ? new SwerveModulesComp9999(
                driveLog.name("Swerve Modules"),
                currentLog,
                new CurrentLimit(90, 70),
                new CurrentLimit(60, 30))
                : new SwerveModulesSim(driveLog.name("Swerve Modules"));
        Gyro gyro = GyroFactory.get(
                driveLog,
                m_swerveKinodynamics,
                m_modules);
        FieldTagMap layout = new FieldTagMap();
        symmetry = FieldSymmetry.get(
                layout.length(), layout.width(), MatchState::getAlliance);
        SwerveLocal swerveLocal = new SwerveLocal(
                driveLog,
                m_swerveKinodynamics,
                m_modules);
        BlipReader tagReader = new BlipReader(driveLog, layout);
        OdometryEstimator odometryEstimate = new OdometryEstimator(
                driveLog,
                m_swerveKinodynamics,
                gyro.white_noise(),
                gyro.bias_noise(),
                RobotBase.isSimulation(),
                false);
        NudgingVisionEstimator visionEstimate = new NudgingVisionEstimator(driveLog);
        FusedEstimator estimate = new FusedEstimator(
                driveLog,
                Takt.get(),
                gyro::getYawNWU,
                swerveLocal::positions,
                tagReader,
                odometryEstimate,
                visionEstimate);
        m_drive = new SwerveDriveSubsystem(
                driveLog,
                estimate,
                swerveLocal);
        m_viz = new AprilTagVisualizer(fieldLogger, t -> m_drive.getState(t).state());
        new RobotPoseVisualization(fieldLogger, () -> m_drive.getState(), "robot");
        new SwerveHistoryVisualization(fieldLogger, m_drive);
        m_camviz = new CameraVisualizer();

        ////////////////////////////////////////////
        //
        // TARGETING
        //

        // Targeting from 2026: aim at the hub, or at the alliance zone.

        Targeter targeter = new Targeter(() -> m_drive.getState().translation());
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

        ////////////////////////////////////////////
        //
        // SUBSYSTEMS
        //
        CanId canId1 = new CanId(17);
        CanId canId2 = new CanId(42);
        CANPort busId = CANPort.CAN_S0;
        NeutralMode100 neutral = NeutralMode100.COAST;
        MotorPhase phase1 = MotorPhase.FORWARD;
        MotorPhase phase2 = MotorPhase.REVERSE;
        CurrentLimit limit = new CurrentLimit(65, 65);
        double gearRatio = 6.0;
        double wheelDiameterM = 0.025;
        Friction friction = new Friction(0.32, 0.32, 0.0, 0.5);
        PIDConstants pid = PIDConstants.makeVelocityPID(0.03);
        PDynamics dynamics = new PDynamics(1);
        VelocityProfileR1 profile = new AccelLimitedVelocityProfileR1(10);
        double tolerance = 0.05;
        VelocityReferenceR1 ref = new VelocityProfileReferenceR1(
                driveLog, () -> profile, tolerance);

        // SUBSYSTEM

        m_subsystem = new DualRollerSubsystem(
                driveLog, currentLog, canId1, canId2, busId, neutral, phase1, phase2, limit,
                friction, pid, gearRatio, wheelDiameterM, dynamics, ref, 0.01, true);

        ////////////////////////////////////////////
        //
        // VISUALIZATIONS
        //
        m_trajectoryViz = new TrajectoryVisualization(fieldLogger);

        ////////////////////////////////////////////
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
            OrbitingCalibrationTarget orbiting = new OrbitingCalibrationTarget(m_groundTruth::get);
            Supplier<Iterable<FieldTag100>> alltags = () -> IterUtil.concat(layout.all(), orbiting.get());
            BlipSimulator.get(alltags, m_groundTruth::get);
            new HandheldBlipSimulator();
            SimulatedTargetWriter.get(symmetry, m_groundTruth::get);
            new StateError(logger, m_groundTruth::get, () -> m_drive.getState(Takt.get()));
        } else {
            m_groundTruth = null;
        }
        ///////////////////////////////////
        ///
        /// EXPERIMENT OVERRIDES
        ///

        // Without cameras, this should always be on.
        Experiments.INSTANCE.override(Experiment.PerfectGyro, true);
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
        // two
        List<Player> s = m_subsystem.players();
        // eight
        List<Player> d = m_drive.players();
        Unison voice1 = new Unison(
                s.get(0),
                s.get(1),
                d.get(0));
        Unison voice2 = new Unison(
                d.get(1),
                d.get(2),
                d.get(3),
                d.get(4),
                d.get(5),
                d.get(6),
                d.get(7));
        // Unison voice3 = new Unison(
        // d.get(4),
        // d.get(5),
        // d.get(6),
        // d.get(7));
        Polyphony allVoices = new Polyphony(voice1, voice2);
        return new Play("Undertale.mid", 1.0, allVoices);
    }

    /**
     * Keeps the tests from conflicting via the use of simulated HAL ports.
     */
    public void close() {
        m_modules.close();
        m_solver.close();
        m_drive.close();
        m_viz.close();
        m_camviz.close();
    }

}
