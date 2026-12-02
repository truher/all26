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
    enum EstimatorChoice {
        A, B
    }

    private final StateEstimator m_A;
    private final StateEstimator m_B;
    private final NamedChooser<EstimatorChoice> m_chooser;
    private EstimatorChoice m_choice;

    public StateEstimatorProxy(StateEstimator a, StateEstimator b) {
        m_A = a;
        m_B = b;
        m_chooser = new NamedChooser<>("State Estimator");
        m_chooser.addDefault(EstimatorChoice.A.name(), EstimatorChoice.A);
        m_chooser.add(EstimatorChoice.B.name(), EstimatorChoice.B);
        m_choice = EstimatorChoice.A;
        // m_chooser.onChange(this::update);
    }

    private void update(EstimatorChoice choice) {
        // Avoid transients when switching estimators.
        double now = Takt.get();
        // Use the *current* estimate. Otherwise the new estimator remembers whatever it
        // thought the last time it was active.
        NoisyStateSE2 state = getState(now);
        m_choice = choice;
        reset(now, state);
    }

    private EstimatorChoice choice() {
        EstimatorChoice selected = m_chooser.getSelected();
        if (selected == m_choice) {
            return m_choice;
        }
        update(selected);
        return selected;
    }

    @Override
    public ImmutableSwerveHistory update(double timestamp) {
        return switch (choice()) {
            case A -> m_A.update(timestamp);
            case B -> m_B.update(timestamp);
            default -> throw new IllegalStateException();
        };
    }

    @Override
    public NoisyStateSE2 getState(double timestampS) {
        return switch (choice()) {
            case A -> m_A.getState(timestampS);
            case B -> m_B.getState(timestampS);
            default -> throw new IllegalStateException();
        };
    }

    @Override
    public void reset(double timestampS, NoisyStateSE2 state) {
        switch (choice()) {
            case A -> m_A.reset(timestampS, state);
            case B -> m_B.reset(timestampS, state);
            default -> throw new IllegalStateException();
        }
    }

    @Override
    public Map<Double, NoisyStateSE2> all() {
        return switch (choice()) {
            case A -> m_A.all();
            case B -> m_B.all();
            default -> throw new IllegalStateException();
        };
    }

    @Override
    public void close() {
        m_chooser.close();
    }

}
