package org.team100.lib.localization;

import java.util.Map;

import org.team100.lib.coherence.Takt;
import org.team100.lib.uncertainty.NoisyStateSE2;
import org.team100.lib.util.NamedChooser;

/**
 * Choose an implementation based on a flag at runtime.
 * 
 * Used to select estimators: the "fusor" one or the "GTSAM" one.
 */
public class StateEstimatorProxy implements StateEstimator {
    private final NamedChooser<StateEstimator> m_chooser;
    private StateEstimator m_choice;

    public StateEstimatorProxy(StateEstimator... estimators) {
        m_chooser = new NamedChooser<>("State Estimator");
        if (estimators.length == 0) {
            estimators = new StateEstimator[] { new NoEstimate() };
        }
        StateEstimator se = estimators[0];
        m_chooser.addDefault(se.getClass().getSimpleName(), se);
        m_choice = se;
        if (estimators.length > 1) {
            for (StateEstimator e : estimators) {
                m_chooser.add(e.getClass().getSimpleName(), e);
            }
        }
    }

    private StateEstimator choice() {
        StateEstimator selected = m_chooser.getSelected();
        if (selected != m_choice) {
            // Need to change, reset with the current estimate.
            // Otherwise the new estimator remembers its state from
            // the last time it was active.
            double now = Takt.get();
            NoisyStateSE2 oldState = m_choice.getState(now);
            m_choice = selected;
            m_choice.reset(now, oldState);
        }
        return m_choice;
    }

    @Override
    public ImmutableSwerveHistory update(double timestamp) {
        return choice().update(timestamp);
    }

    @Override
    public NoisyStateSE2 getState(double timestampS) {
        return choice().getState(timestampS);
    }

    @Override
    public void reset(double timestampS, NoisyStateSE2 state) {
        choice().reset(timestampS, state);
    }

    @Override
    public Map<Double, NoisyStateSE2> all() {
        return choice().all();
    }

    @Override
    public void close() {
        m_chooser.close();
    }

}
