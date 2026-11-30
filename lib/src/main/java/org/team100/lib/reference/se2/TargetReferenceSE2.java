package org.team100.lib.reference.se2;

import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import org.team100.frc2026.field.FieldConstants2026;
import org.team100.lib.geometry.r2.StateR2;
import org.team100.lib.geometry.r2.VelocityR2;
import org.team100.lib.state.ControlR1;
import org.team100.lib.state.ControlSE2;
import org.team100.lib.state.StateR1;
import org.team100.lib.state.StateSE2;
import org.team100.lib.targeting.Solution;
import org.team100.lib.targeting.Solver;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Translation2d;

/** Use a delegate for cartesian reference, and a target for rotation. */
public class TargetReferenceSE2 implements ReferenceSE2 {

    private final ReferenceSE2 m_delegate;
    private final Solver m_solver;
    private final BooleanSupplier m_override;
    private final Supplier<Optional<Alliance>> m_alliance;

    public TargetReferenceSE2(
            ReferenceSE2 delegate,
            Solver solver,
            BooleanSupplier override,
            Supplier<Optional<Alliance>> alliance) {
        m_delegate = delegate;
        m_solver = solver;
        m_override = override;
        m_alliance = alliance;
    }

    public void initialize(StateSE2 measurement) {
        m_delegate.initialize(measurement);
    }

    public StateSE2 current() {
        return override(m_delegate.current());
    }

    public ControlSE2 next() {
        return override(m_delegate.next());
    }

    public boolean done() {
        return m_delegate.done();
    }

    public StateSE2 goal() {
        return m_delegate.goal();
    }

    public double toGo() {
        return m_delegate.toGo();
    }

    private StateSE2 override(StateSE2 state) {
        if (!m_override.getAsBoolean())
            return state;
        Optional<Translation2d> oTarget = FieldConstants2026.TARGET(
                m_alliance.get(),
                state.translation());
        if (oTarget.isEmpty())
            return state;
        StateR2 target = new StateR2(oTarget.get(), VelocityR2.ZERO);
        Optional<Solution> oSolution = m_solver.solve(state, target);
        if (oSolution.isEmpty())
            return state;
        Solution solution = oSolution.get();
        StateR1 theta = new StateR1(
                solution.azimuth().getRadians(),
                solution.azimuthVelocity());
        return new StateSE2(state.x(), state.y(), theta);
    }

    private ControlSE2 override(ControlSE2 control) {
        if (!m_override.getAsBoolean())
            return control;
        Optional<Translation2d> oTarget = FieldConstants2026.TARGET(
                m_alliance.get(),
                control.translation());
        if (oTarget.isEmpty())
            return control;
        StateR2 target = new StateR2(oTarget.get(), VelocityR2.ZERO);
        Optional<Solution> oSolution = m_solver.solve(control.state(), target);
        if (oSolution.isEmpty())
            return control;
        Solution solution = oSolution.get();
        ControlR1 theta = new ControlR1(
                solution.azimuth().getRadians(),
                solution.azimuthVelocity());
        return new ControlSE2(control.x(), control.y(), theta);
    }

}
