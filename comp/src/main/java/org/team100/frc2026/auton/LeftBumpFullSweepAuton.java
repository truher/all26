package org.team100.frc2026.auton;

import static org.wpilib.command2.Commands.parallel;
import static org.wpilib.command2.Commands.sequence;

import java.util.List;
import java.util.function.Function;
import java.util.stream.Stream;

import org.team100.frc2026.field.FieldConstants2026;
import org.team100.frc2026.robot.Machinery;
import org.team100.lib.config.AnnotatedCommand;
import org.team100.lib.controller.se2.ControllerSE2;
import org.team100.lib.geometry.se2.DirectionSE2;
import org.team100.lib.geometry.se2_universal_cover.WindingPose2d;
import org.team100.lib.geometry.se2_universal_cover.WindingWaypointSE2;
import org.team100.lib.localization.map.FieldSymmetry;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.path.se2.PathSE2Factory;
import org.team100.lib.subsystems.se2.commands.DriveWithTrajectoryFunction;
import org.team100.lib.subsystems.swerve.kinodynamics.SwerveKinodynamics;
import org.team100.lib.trajectory.se2.TrajectorySE2;
import org.team100.lib.trajectory.se2.TrajectorySE2Factory;
import org.team100.lib.trajectory.se2.TrajectorySE2Planner;
import org.team100.lib.trajectory.se2.constraint.TimingConstraint;
import org.team100.lib.trajectory.se2.constraint.TimingConstraintFactory;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.geometry.Pose2d;

/** An example of a simple sequence */
public class LeftBumpFullSweepAuton implements AnnotatedCommand {
    private final LoggerFactory log;
    private final FieldSymmetry symmetry;

    private final TrajectorySE2Factory trajectoryFactory;
    private final PathSE2Factory pathFactory;
    private final TrajectorySE2Planner planner;
    private final Command command;

    public LeftBumpFullSweepAuton(
            LoggerFactory parent,
            FieldSymmetry symmetry,
            SwerveKinodynamics kinodynamics,
            ControllerSE2 controller,
            Machinery machinery) {
        log = parent.name(name());
        this.symmetry = symmetry;
        // In meters/second
        double maxBumpVelocity = 2;

        List<TimingConstraint> new_constraints = Stream.concat(
                new TimingConstraintFactory(kinodynamics).auto().stream(),
                BumpZones.constraint(maxBumpVelocity).stream()).toList();

        trajectoryFactory = new TrajectorySE2Factory(new_constraints);
        pathFactory = new PathSE2Factory();
        planner = new TrajectorySE2Planner(pathFactory, trajectoryFactory);
        DriveWithTrajectoryFunction Cycle1 = new DriveWithTrajectoryFunction(
                log.name("Cycle1"), machinery.m_drive, controller,
                machinery.m_trajectoryViz, this::t1);
        DriveWithTrajectoryFunction Cycle2 = new DriveWithTrajectoryFunction(
                log.name("Cycle1"), machinery.m_drive, controller,
                machinery.m_trajectoryViz, this::t2);

        // Intake, score
        command = sequence(
                parallel(
                        Cycle1.until(Cycle1::isDone).withTimeout(8),
                        sequence(
                                Commands.waitUntil(() -> FieldConstants2026
                                        .isInNeutralZone(machinery.m_drive.getState().translation())),
                                (machinery.m_intakeExtend.goToExtendedPosition()
                                        .andThen(machinery.m_intake.intake())).withTimeout(4),

                                Commands.waitUntil(() -> FieldConstants2026
                                        .isInAllianceZone(symmetry.alliance(),
                                                machinery.m_drive.getState().translation())),
                                parallel(
                                        machinery.m_intake.stop(),
                                        // machinery.m_intakeExtend.goToRetractedPosition(),
                                        machinery.m_shooter.auto())
                                        .withTimeout(4))),
                parallel(
                        Cycle2.until(Cycle2::isDone),
                        Commands.waitUntil(() -> FieldConstants2026
                                .isInNeutralZone(machinery.m_drive.getState().translation()))
                                .andThen(
                                        machinery.m_intake.intake())));
    }

    @Override
    public String name() {
        return "Full Sweep from Left Bump";
    }

    TrajectorySE2 t1(Pose2d startingPose) {
        List<WindingWaypointSE2> waypoints = List.of(
                new WindingWaypointSE2(new WindingPose2d(startingPose),
                        new DirectionSE2(1, -0.2, 0), 1),
                new WindingWaypointSE2(new WindingPose2d(7.75, 7, Math.toRadians(90)),
                        new DirectionSE2(0.1, -1, 0), 1),
                new WindingWaypointSE2(new WindingPose2d(7.75, 1, Math.toRadians(90)),
                        new DirectionSE2(0, -1, 0), 1),
                new WindingWaypointSE2(new WindingPose2d(7, 4, Math.toRadians(270)),
                        new DirectionSE2(0, 1, 0), 1),
                new WindingWaypointSE2(StartingPositions.LEFT_BUMP,
                        new DirectionSE2(-1, 0, 0), 1),
                new WindingWaypointSE2(AutonPositions.SHOOT_LEFT,
                        new DirectionSE2(-1, -1, 0), 1));
        return planner.restToRest(symmetry.imageExclusive(waypoints));
    }

    TrajectorySE2 t2(Pose2d startingPose) {
        List<WindingWaypointSE2> waypoints = List.of(
                new WindingWaypointSE2(new WindingPose2d(startingPose),
                        new DirectionSE2(1, -0.2, 0), 1),
                new WindingWaypointSE2(AutonPositions.LEFT_BUMP_180DEG,
                        new DirectionSE2(1, 0, 0), 1),
                new WindingWaypointSE2(new WindingPose2d(7.5, 4, Math.toRadians(90)),
                        new DirectionSE2(0, -1, 0), 1));
        return planner.restToRest(symmetry.imageExclusive(waypoints));
    }

    @Override
    public Command command() {
        return command;
    }

    @Override
    public Pose2d start() {
        return symmetry.image(StartingPositions.LEFT_BUMP.pose2d());
    }

    @Override
    public List<Function<Pose2d, TrajectorySE2>> trajectoryFns() {
        return List.of(this::t1, this::t2);
    }

}
