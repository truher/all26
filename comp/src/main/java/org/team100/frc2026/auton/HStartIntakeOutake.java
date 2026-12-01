package org.team100.frc2026.auton;

import static org.wpilib.command2.Commands.parallel;
import static org.wpilib.command2.Commands.repeatingSequence;
import static org.wpilib.command2.Commands.sequence;

import java.util.List;
import java.util.function.BooleanSupplier;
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
import org.team100.lib.trajectory.se2.constraint.CapsizeAccelerationConstraint;
import org.team100.lib.trajectory.se2.constraint.ConstantConstraint;
import org.team100.lib.trajectory.se2.constraint.TimingConstraint;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.geometry.Pose2d;

public class HStartIntakeOutake implements AnnotatedCommand {
    private final LoggerFactory log;
    private final FieldSymmetry symmetry;

    private final Machinery machinery;
    private final TrajectorySE2Planner planner;
    private final Command command;

    public HStartIntakeOutake(
            LoggerFactory parent,
            FieldSymmetry symmetry,
            SwerveKinodynamics kinodynamics,
            ControllerSE2 controller,
            Machinery machinery) {
        log = parent.name(name());
        this.symmetry = symmetry;
        this.machinery = machinery;

        double bumpV = 2; // cartesian velocity over the bump
        List<TimingConstraint> new_constraints = Stream.concat(
                BumpZones.constraint(bumpV).stream(),
                List.of(
                        // high velocity, moderate accel
                        new ConstantConstraint(8, 20),
                        // absolute maxima
                        // new SwerveDriveDynamicsConstraint(log, kinodynamics, 1, 1),
                        // high yaw limits
                        // new YawRateConstraint(log, 8, 20),
                        // moderate capsize limits. Note we're not actually concerned about capsize
                        // here, we just want to limit tire tread shear
                        new CapsizeAccelerationConstraint(8, 20)).stream())
                .toList();
        TrajectorySE2Factory trajectoryFactory = new TrajectorySE2Factory(new_constraints);
        PathSE2Factory pathFactory = new PathSE2Factory();
        planner = new TrajectorySE2Planner(pathFactory, trajectoryFactory);
        DriveWithTrajectoryFunction IntakeSetUp = new DriveWithTrajectoryFunction(
                log.name("IntakeSetUp"), machinery.m_drive, controller,
                machinery.m_trajectoryViz, this::t1);

        command = sequence(
                parallel(
                        IntakeSetUp.until(IntakeSetUp::isDone).withTimeout(6),
                        // Assumed that the intake shouldn't deploy over the bump
                        sequence(
                                Commands.waitUntil(() -> FieldConstants2026
                                        .isInNeutralZone(machinery.m_drive.getState().translation())),
                                parallel(machinery.m_intakeExtend.goToExtendedPosition()
                                        .andThen(machinery.m_intake.intake())).withTimeout(3),

                                Commands.waitUntil(() -> FieldConstants2026
                                        .isInAllianceZone(symmetry.alliance(),
                                                machinery.m_drive.getState().translation())),
                                parallel(
                                        machinery.m_intake.stop(),
                                        machinery.m_intakeExtend.AgitationPosition(),
                                        machinery.m_feeder.proportional(),
                                        machinery.m_conveyor.convey(),
                                        machinery.m_shooter.shooterFullspeed()))));
    }

    @Override
    public Pose2d start() {
        return symmetry.image(StartingPositions.CENTER_BACK.pose2d());
    }

    @Override
    public String name() {
        return "HStartIntakeOutake";
    }

    @Override
    public Command command() {
        return command;
    }

    @Override
    public List<Function<Pose2d, TrajectorySE2>> trajectoryFns() {
        return List.of(this::t1);
    }

    TrajectorySE2 t1(Pose2d startingPose) {
        List<WindingWaypointSE2> waypoints = List.of(
                new WindingWaypointSE2(new WindingPose2d(startingPose), new DirectionSE2(1, -0.3, 0), 1),

                new WindingWaypointSE2(new WindingPose2d(3, 7.3, Math.toRadians(0)), new DirectionSE2(1, 1, 0), 1),

                new WindingWaypointSE2(new WindingPose2d(4, 7.3, Math.toRadians(0)), new DirectionSE2(1, 0, 0), 1),

                new WindingWaypointSE2(new WindingPose2d(7.6, 6.8, Math.toRadians(270)), new DirectionSE2(1, -1, 1), 1),

                new WindingWaypointSE2(new WindingPose2d(7.3, 0.9, Math.toRadians(255)), new DirectionSE2(0, -1, 0), 1),

                new WindingWaypointSE2(new WindingPose2d(8.2, 0.9, Math.toRadians(90)), new DirectionSE2(1, 0, 0), 1),

                new WindingWaypointSE2(new WindingPose2d(7.8, 6.8, Math.toRadians(90)), new DirectionSE2(-1, 1, 0), 1),

                new WindingWaypointSE2(new WindingPose2d(3.1, 6.3, Math.toRadians(270)), new DirectionSE2(-1, -1, 0),
                        1),

                new WindingWaypointSE2(StartingPositions.CENTER_BACK, new DirectionSE2(1, -0.3, 0), 1)

        //
        );

        return planner.restToRest(symmetry.imageExclusive(waypoints));
    }

    /** Runs the commands according to the condition, interrupting to transition. */
    @SuppressWarnings("unused")
    private Command toggle(BooleanSupplier condition, Command whenTrue, Command whenFalse) {
        return repeatingSequence(whenFalse.until(condition), whenTrue.onlyWhile(condition));
    }

    @SuppressWarnings("unused")
    private boolean intakeExtended() {
        return machinery.m_intakeExtend.isOut();
    }

    @SuppressWarnings("unused")
    private boolean inNeutralZone() {
        return FieldConstants2026.isInNeutralZone(machinery.m_drive.getState().translation());
    }

}