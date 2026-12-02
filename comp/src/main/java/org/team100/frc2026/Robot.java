package org.team100.frc2026;

import java.nio.file.Paths;
import java.util.Optional;

import org.team100.frc2026.auton.Autons;
import org.team100.frc2026.robot.Binder;
import org.team100.frc2026.robot.Machinery;
import org.team100.frc2026.robot.Prewarmer;
import org.team100.lib.camera.CameraCalibrator;
import org.team100.lib.camera.OffsetCalibrator;
import org.team100.lib.coherence.Cache;
import org.team100.lib.coherence.Takt;
import org.team100.lib.config.AnnotatedCommand;
import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.framework.TimedRobot100;
import org.team100.lib.logging.LogPoller;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.Logging;
import org.team100.lib.logging.RobotLog;
import org.team100.lib.motor.ctre.CTREStartup;
import org.team100.lib.network.Sync;
import org.team100.lib.util.Startup;
import org.team100.lib.visualization.AutonVisualization;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.networktables.NetworkTableInstance;

import gtsam.Point2;

/**
 * This is the main robot class, which wires up events from TimedRobot100.
 */
public class Robot extends TimedRobot100 {
    static {
        // To help find the GTSAM lib.
        String cwd = Paths.get("").toAbsolutePath().toString();
        System.out.println("CWD: " + cwd);
        System.out.flush();
    }
    private final RobotLog m_robotLog;
    private final Sync m_sync;
    private final Machinery m_machinery;
    private final AutonVisualization m_autoViz;
    private final Autons m_autons;
    private final Binder m_binder;
    private final Command m_play;
    private final OffsetCalibrator offsetCalibrator;
    private final CameraCalibrator cameraCalibrator;
    // private Optional<Alliance> m_alliance;

    // figuring out the field logging again
    // Field2d f = new Field2d();
    // FieldObject2d asdf = f.getObject("asdf");

    public Robot() {
        Startup.start();
        CTREStartup.start();

        Point2 p = new Point2(4, 5);
        System.out.printf("GTSAM p %f %f\n", p.x(), p.y());

        System.out.printf("Robot class: %s\n",
                this.getClass().getName());
        LoggerFactory log = Logging.root();
        LoggerFactory fieldLogger = Logging.field();
        m_robotLog = new RobotLog(log);
        m_sync = new Sync(NetworkTableInstance.getDefault());
        m_machinery = new Machinery(log, fieldLogger, m_robotLog.totalCurrentLog());
        m_binder = new Binder(log, m_machinery);
        m_autons = new Autons(log, m_machinery);
        m_autoViz = new AutonVisualization(fieldLogger, m_autons::getAnnotated);
        // m_autons.onChange(m_autoViz::show);

        // Update the auton viz if the alliance state changes (e.g. in sim)
        // addPeriodic(this::allianceChangeAutonViz, 1);

        // Play music
        m_play = Commands.repeatingSequence(m_machinery.play());

        // Periodically check to see if we should run the offset calibrator.
        offsetCalibrator = new OffsetCalibrator(log);
        addPeriodic(offsetCalibrator::execute, 1);

        // Periodically check to see if we should run the camera calibrator.
        cameraCalibrator = new CameraCalibrator(log);
        addPeriodic(cameraCalibrator::execute, 1);

        // Try to get Java to load all the classes.
        Prewarmer.init(m_machinery);
        System.out.printf("Total Logger Keys: %d\n", Logging.keyCount());
    }

    // private void allianceChangeAutonViz() {
    //     Optional<Alliance> alliance = MatchState.getAlliance();
    //     if (m_alliance == null || !alliance.equals(m_alliance)) {
    //         m_alliance = alliance;
    //         m_autoViz.show();
    //     }
    // }

    /** Called in the main loop. */
    @Override
    public void robotPeriodic() {
        // Advance the drumbeat.
        Takt.update();
        // reply to sync requests.
        m_sync.run();
        // Take all the measurements we can, as soon and quickly as possible.
        Cache.refresh();
        // Run one iteration of the command scheduler.
        CommandScheduler.getInstance().run();
        // Poll for logs after all the actuation is done
        LogPoller.log();
        if (Experiments.INSTANCE.enabled(Experiment.FlushOften)) {
            NetworkTableInstance.getDefault().flush();
        }
        // System.out.printf("leftX %f\n", m_binder.m_driver.leftX());
        // System.out.printf("RightX %f\n", m_binder.m_driver.rightX());
        // System.out.printf("RightY %f\n", m_binder.m_driver.rightY());
        // System.out.printf("leftY %f\n", m_binder.m_driver.leftY());
        // System.out.printf("Right Trigger %f\n",
        // m_binder.m_driver.RightTriggerAxis());
        // System.out.printf(" Left Trigger %f\n", m_binder.m_driver.LeftTriggerAxis());
    }

    ///////////////////////////////////////////////
    //
    // INITIALIZERS, DO NOT CHANGE THESE
    //

    /** Forces the robot pose to the starting pose for the auton. */
    @Override
    public void autonomousInit() {
        AnnotatedCommand ac = m_autons.getAnnotated();
        if (ac == null)
            return;
        Pose2d start = ac.start();
        if (start != null) {
            m_machinery.resetPose(start);
        }
        Command auton = ac.command();
        if (auton == null)
            return;
        CommandScheduler.getInstance().schedule(auton);
    }

    @Override
    public void teleopInit() {
        CommandScheduler.getInstance().cancelAll();
        // don't show the auton in teleop
        m_autoViz.hide();
    }

    // TODO: revive test mode for 2027
    // @Override
    // public void testInit() {
    // System.out.println("*************************************");
    // System.out.println("TEST MODE!");
    // System.out.println("To run tests, hold down 'a' and 'b'");
    // }

    @Override
    public void close() {
        super.close();
        m_machinery.close();
        m_autons.close();
        m_binder.close();
        offsetCalibrator.close();
        cameraCalibrator.close();
    }

    ///////////////////////////////////////////////
    //
    // EXIT: CLEAN UP
    //

    @Override
    public void disabledExit() {
        CommandScheduler.getInstance().cancelAll();
    }

    ////////////////////////////////////////////////
    //
    // LEAVE ALL THESE EMPTY
    //

    @Override
    public void simulationInit() {
    }

    @Override
    public void disabledInit() {
        // show the auton again when disabling.
        m_autoViz.show();
        // play music
        CommandScheduler.getInstance().schedule(m_play);
    }

    @Override
    public void simulationPeriodic() {
    }

    @Override
    public void disabledPeriodic() {
    }

    @Override
    public void autonomousPeriodic() {
    }

    @Override
    public void teleopPeriodic() {
    }

    @Override
    public void autonomousExit() {
    }

    @Override
    public void teleopExit() {
    }
}
