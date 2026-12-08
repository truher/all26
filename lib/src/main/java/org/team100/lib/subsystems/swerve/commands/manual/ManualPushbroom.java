package org.team100.lib.subsystems.swerve.commands.manual;

import java.util.Optional;
import java.util.function.Supplier;

import org.team100.lib.config.DriverSkill;
import org.team100.lib.controller.r1.FeedbackR1;
import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.framework.TimedRobot100;
import org.team100.lib.geometry.GeometryUtil;
import org.team100.lib.geometry.se2.AccelerationSE2;
import org.team100.lib.geometry.se2.VelocitySE2;
import org.team100.lib.hid.DriverVelocity;
import org.team100.lib.logging.Level;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.ControlR1Logger;
import org.team100.lib.logging.LoggerFactory.DoubleLogger;
import org.team100.lib.profile.r1.TrapezoidProfileR1;
import org.team100.lib.state.ControlR1;
import org.team100.lib.state.StateR1;
import org.team100.lib.state.StateSE2;
import org.team100.lib.state.VelocityControlSE2;
import org.team100.lib.subsystems.swerve.SwerveDriveSubsystem;
import org.team100.lib.subsystems.swerve.kinodynamics.SwerveKinodynamics;
import org.team100.lib.subsystems.swerve.kinodynamics.limiter.SwerveLimiter;
import org.team100.lib.util.Math100;
import org.wpilib.command2.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Rotation2d;

/**
 * A version of DriveFieldRelative that orients the "front" in the direction of
 * travel, using the approach of DriveProfiledReefLock.
 */
public class ManualPushbroom extends Command {
    private static final double PROFILE_SPEED = 0.75;
    private static final double PROFILE_ACCEL = 0.75;

    /**
     * Velocity control in control units, [-1,1] on all axes. This needs to be
     * mapped to a feasible velocity control as early as possible.
     * Must be smoothed.
     */
    private final Supplier<DriverVelocity> m_twistSupplier;
    private final Supplier<Optional<Alliance>> m_alliance;
    private final SwerveDriveSubsystem m_drive;
    private final SwerveLimiter m_limiter;
    private final SwerveKinodynamics m_swerveKinodynamics;
    private final FeedbackR1 m_thetaFeedback;

    private final DoubleLogger m_log_goal_theta;
    private final ControlR1Logger m_log_setpoint_theta;
    private final DoubleLogger m_log_theta_FF;
    private final DoubleLogger m_log_theta_FB;
    private final DoubleLogger m_log_output_omega;

    private VelocitySE2 m_v;
    private ControlR1 m_thetaSetpoint = null;

    public ManualPushbroom(
            LoggerFactory parent,
            SwerveKinodynamics swerveKinodynamics,
            FeedbackR1 thetaController,
            Supplier<DriverVelocity> twistSupplier,
            Supplier<Optional<Alliance>> alliance,
            SwerveDriveSubsystem drive,
            SwerveLimiter limiter) {
        LoggerFactory log = parent.type(this);
        m_twistSupplier = twistSupplier;
        m_alliance = alliance;
        m_drive = drive;
        m_limiter = limiter;
        m_thetaFeedback = thetaController;
        m_log_goal_theta = log.doubleLogger(Level.TRACE, "goal/theta");
        m_log_setpoint_theta = log.ControlR1Logger(Level.TRACE, "setpoint/theta");
        m_log_theta_FF = log.doubleLogger(Level.TRACE, "thetaFF");
        m_log_theta_FB = log.doubleLogger(Level.TRACE, "thetaFB");
        m_log_output_omega = log.doubleLogger(Level.TRACE, "output/omega");
        m_swerveKinodynamics = swerveKinodynamics;
        addRequirements(m_drive);
    }

    @Override
    public void initialize() {
        System.out.println("manual pushbroom init");
        // make sure the limiter knows what we're doing
        StateSE2 state = m_drive.getState();
        m_limiter.updateSetpoint(state.velocity());
        m_v = VelocitySE2.ZERO;
        m_thetaSetpoint = state.theta().control();
    }

    @Override
    public void execute() {
        DriverVelocity t = m_twistSupplier.get();
        StateSE2 s = m_drive.getState();

        // maybe override omega.
        VelocitySE2 maybeOverridden = apply(s, t);

        // scale for driver skill.
        VelocitySE2 scaled = GeometryUtil.scale(maybeOverridden, DriverSkill.level().scale());
        // Apply field-relative limits.

        if (Experiments.INSTANCE.enabled(Experiment.UseSwerveLimiter)) {
            scaled = m_limiter.apply(scaled);
        }
        // Compute field-relative accel from backwards finite difference.
        VelocitySE2 v = scaled;
        // Because this is field-relative, there is no centrifugal force.
        AccelerationSE2 a = v.accel(m_v, TimedRobot100.LOOP_PERIOD_S);
        m_v = v;
        m_drive.set(new VelocityControlSE2(v, a));
    }

    private VelocitySE2 apply(
            final StateSE2 state,
            final DriverVelocity twist1_1) {
        final DriverVelocity clipped = twist1_1.clip(1.0);
        final VelocitySE2 control = VelocitySE2.scale(
                clipped,
                m_alliance,
                m_swerveKinodynamics.getMaxDriveVelocityM_S(),
                m_swerveKinodynamics.getMaxAngleSpeedRad_S());

        // Current yaw and omega measurement.
        StateR1 measurement = state.theta();

        // Make sure the current setpoint is near the current measurement.
        m_thetaSetpoint = new ControlR1(
                Math100.getMinDistance(measurement.x(), m_thetaSetpoint.x()),
                m_thetaSetpoint.v());

        // Feedback uses the current setpoint, which was set previously.
        double thetaFB = m_thetaFeedback.calculate(state.theta(), m_thetaSetpoint.state());

        Optional<Rotation2d> opt = control.angle();
        if (opt.isEmpty()) {
            // goal is to stop
            return control;
        }

        // Goal is the direction of travel
        // Use an equivalent angle near the current measurement.
        double goal = Math100.getMinDistance(measurement.x(), opt.get().getRadians());

        // Step the setpoint along the profile towards the goal.
        TrapezoidProfileR1 profile = makeProfile(state.velocity().norm());
        m_thetaSetpoint = profile.calculate(
                TimedRobot100.LOOP_PERIOD_S, m_thetaSetpoint, new StateR1(goal, 0));

        double thetaFF = m_thetaSetpoint.v();

        double omega = Math.clamp(
                thetaFF + thetaFB,
                -m_swerveKinodynamics.getMaxAngleSpeedRad_S(),
                m_swerveKinodynamics.getMaxAngleSpeedRad_S());

        VelocitySE2 twistWithSnapM_S = new VelocitySE2(
                control.x(), control.y(), omega);

        m_log_goal_theta.log(() -> goal);
        m_log_setpoint_theta.log(() -> m_thetaSetpoint);
        m_log_theta_FF.log(() -> thetaFF);
        m_log_theta_FB.log(() -> thetaFB);
        m_log_output_omega.log(() -> omega);

        return twistWithSnapM_S;
    }

    /**
     * For this profile we really want to get there, so it is fast all the time.
     */
    private TrapezoidProfileR1 makeProfile(double currentVelocity) {
        return new TrapezoidProfileR1(
                m_swerveKinodynamics.getMaxAngleSpeedRad_S() * PROFILE_SPEED,
                m_swerveKinodynamics.getMaxAngleAccelRad_S2() * PROFILE_ACCEL,
                0.01);
    }

}
