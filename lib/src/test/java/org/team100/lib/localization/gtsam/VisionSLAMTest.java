package org.team100.lib.localization.gtsam;

import java.util.Collection;
import java.util.List;

import org.junit.jupiter.api.Test;

import gtsam.FixedLagSmoother.KeyTimestampMap;
import gtsam.NonlinearFactorGraph;
import gtsam.Values;

public class VisionSLAMTest {
    @Test
    void test0() {
        Values m_result = new Values();
        List<Correspondence> corners = List.of();
        NonlinearFactorGraph newFactors = new NonlinearFactorGraph();
        Values newValues = new Values();
        KeyTimestampMap newTimestamps = new KeyTimestampMap();
        @SuppressWarnings("unused")
        Collection<Long> t = VisionSLAM.vision(m_result, corners, newFactors, newValues, newTimestamps);

    }
}
