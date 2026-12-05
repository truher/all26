package org.team100.lib.localization.gtsam;

import java.util.ArrayList;
import java.util.List;

import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;

public class CornerFilter {

    public CornerFilter() {
    }

    public List<Correspondence> filter(List<Correspondence> measurements) {
        List<Correspondence> filtered = new ArrayList<>();
        for (Correspondence m : measurements) {
            if (Experiments.INSTANCE.enabled(Experiment.IgnoreVision)) {
                continue;
            }
            filtered.add(m);
        }
        return filtered;
    }
}
