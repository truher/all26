package org.team100.frc2026.auton;

import org.team100.frc2026.robot.Machinery;
import org.team100.lib.config.AnnotatedCommand;
import org.team100.lib.config.AutonChooser;
import org.team100.lib.controller.se2.ControllerSE2;
import org.team100.lib.controller.se2.FullStateControllerSE2;
import org.team100.lib.logging.LoggerFactory;
import org.wpilib.command2.Command;

/**
 * Populates the Auton chooser with all available autons.
 * 
 * It's a good idea to instantiate them all here, even if you're not using them
 * all, even if they're just in development, so they don't rot.
 * 
 * In 2026, the field is rotationally symmetric, so there's no need to fill out
 * the "Alliance" part of the annotated command.
 */
public class Autons {
    private final AutonChooser m_autonChooser;

    public Autons(LoggerFactory rootLogger, Machinery machinery) {
        LoggerFactory log = rootLogger.name("Auton");
        ControllerSE2 controller = new FullStateControllerSE2(log,
                2.9, // P for x/y
                3.5, // P for theta
                0.025, // P for v
                0.01, // P for omega
                0.02, // x tolerance
                0.3, // theta tolerance
                1, // v tolerance
                1);// omega tolerance
        m_autonChooser = new AutonChooser();
        m_autonChooser.add(new DoNothing());

        // These are for training, see
        // https://docs.google.com/document/d/1sSncYjKAp9Fh6xd_zrAt39hOhBcCyGkcvSjClX0NMxk
        m_autonChooser.add(new IntakeOutake(
                log,
                machinery.m_swerveKinodynamics,
                controller,
                machinery));
        m_autonChooser.add(new AheadTwoMeters(
                log,
                machinery.m_swerveKinodynamics,
                controller,
                machinery));
        m_autonChooser.add(new AheadTwoMetersWithRotation(
                log,
                machinery.m_swerveKinodynamics,
                controller,
                machinery));
        m_autonChooser.add(new IntakeOutakeLTrenchReturn(
                log,
                machinery.m_swerveKinodynamics,
                controller,
                machinery));
        m_autonChooser.add(new IntakeOutakeLTrench(
                log,
                machinery.m_swerveKinodynamics,
                controller,
                machinery));
        m_autonChooser.add(new IntakeOutakeRTrench(
                log,
                machinery.m_swerveKinodynamics,
                controller,
                machinery));
        m_autonChooser.add(new IntakeOutakeHopper(
                log,
                machinery.m_swerveKinodynamics,
                controller,
                machinery));
        m_autonChooser.add(new IntakeOutakeRTrenchReturn(
                log,
                machinery.m_swerveKinodynamics,
                controller,
                machinery));
        m_autonChooser.add(new IntakeOutakeHStartSwoop(
                log,
                machinery.m_swerveKinodynamics,
                controller,
                machinery));
        m_autonChooser.add(new IntakeOutakeRStartSwoop(
                log,
                machinery.m_swerveKinodynamics,
                controller,
                machinery));
        m_autonChooser.add(new IntakeOutakeLStartSwoop(
                log,
                machinery.m_swerveKinodynamics,
                controller,
                machinery));

        // The following were from CVE in 2026

    }

    public Command get() {
        AnnotatedCommand annotatedCommand = getAnnotated();
        if (annotatedCommand == null)
            return null;
        return annotatedCommand.command();
    }

    public AnnotatedCommand getAnnotated() {
        return m_autonChooser.get();
    }

    // public void onChange(Consumer<AnnotatedCommand> listener) {
    // m_autonChooser.onChange(listener);
    // }

    public void close() {
        m_autonChooser.close();
    }

}