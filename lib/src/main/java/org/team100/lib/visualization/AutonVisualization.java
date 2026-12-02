package org.team100.lib.visualization;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Function;
import java.util.function.Supplier;

import org.team100.lib.config.AnnotatedCommand;
import org.team100.lib.geometry.se2_universal_cover.WindingPose2d;
import org.team100.lib.logging.Level;
import org.team100.lib.logging.LogPoller;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.StructArrayLogger;
import org.team100.lib.trajectory.se2.TrajectorySE2;
import org.team100.lib.trajectory.se2.TrajectorySE2Entry;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;

/**
 * Shows positions and trajectories.
 */
public class AutonVisualization {
    private static final boolean DEBUG = false;
    private final StructArrayLogger<Pose2d> m_log_poses;
    private final StructArrayLogger<Pose2d> m_log_paths;
    private final Supplier<AnnotatedCommand> m_choice;
    private AnnotatedCommand m_cmd;
    private Optional<Alliance> m_alliance;
    private boolean m_show;

    public AutonVisualization(LoggerFactory fieldLogger, Supplier<AnnotatedCommand> chooser) {
        m_log_poses = fieldLogger.structArrayLogger(Level.COMP, "auton_poses", Pose2d.struct);
        m_log_paths = fieldLogger.structArrayLogger(Level.COMP, "auton_paths", Pose2d.struct);
        m_choice = chooser;
        // show by default
        m_show = true;
        LogPoller.register(this::run);
    }

    public void run() {
        if (!m_show) {
            // don't show anything at all
            if (DEBUG)
                System.out.println("no show");
            return;
        }
        AnnotatedCommand cmd = m_choice.get();
        Optional<Alliance> alliance = MatchState.getAlliance();
        if (cmd == m_cmd && alliance.equals(m_alliance)) {
            // nothing has changed, no need to show again.
            if (DEBUG)
                System.out.println("no change");
            return;
        }
        // something has changed, so show.
        m_cmd = cmd;
        m_alliance = alliance;
        show();
    }

    /** Remove the logged poses. */
    void clear() {
        m_log_poses.log(() -> new Pose2d[] {});
        m_log_paths.log(() -> new Pose2d[] {});
    }

    /** Stop showing anything */
    public void hide() {
        clear();
        m_show = false;
    }

    /** Show whatever is selected */
    public void show() {
        AnnotatedCommand cmd = m_choice.get();
        m_show = true;
        if (cmd == null) {
            if (DEBUG)
                System.out.println("AutonVisualization: no command");
            return;
        }
        List<Pose2d> poseSamples = new ArrayList<>();
        Pose2d startPose = cmd.start();
        if (startPose == null) {
            clear();
            if (DEBUG)
                System.out.println("AutonVisualization: no start");
            return;
        }
        poseSamples.add(startPose);
        List<Function<Pose2d, TrajectorySE2>> tfns = cmd.trajectoryFns();
        if (tfns.isEmpty()) {
            clear();
            if (DEBUG)
                System.out.println("AutonVisualization: no trajectory fns");
            return;
        }

        List<Pose2d> pointList = new ArrayList<>();
        for (Function<Pose2d, TrajectorySE2> tfn : tfns) {
            TrajectorySE2 t = tfn.apply(startPose);
            // Use startPose here so that the next trajectory starts in the right place.
            startPose = t.getLastPoint().point().point().waypoint().pose().pose2d();
            poseSamples.add(startPose);

            // Sample the path at 4 Hz.
            for (double time = 0; time < t.duration(); time += 0.25) {
                WindingPose2d pose = t.sample(time).point().point().waypoint().pose();
                poseSamples.add(pose.pose2d());
                if (DEBUG)
                    System.out.printf("AutonVisualization: sample %f %s\n", time, pose);
            }

            // All the points along the trajectory.
            List<TrajectorySE2Entry> e = t.getPoints();
            for (TrajectorySE2Entry ee : e) {
                pointList.add(ee.point().point().waypoint().pose().pose2d());
            }
        }

        if (DEBUG)
            System.out.println("AutonVisualization log path");
        m_log_paths.log(() -> pointList.toArray(Pose2d[]::new));

        if (DEBUG)
            System.out.println("AutonVisualization log samples");
        m_log_poses.log(() -> poseSamples.toArray(Pose2d[]::new));

        if (DEBUG)
            System.out.println("AutonVisualization done");
    }

}
