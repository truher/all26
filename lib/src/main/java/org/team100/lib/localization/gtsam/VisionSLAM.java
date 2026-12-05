package org.team100.lib.localization.gtsam;

import gtsam.FixedLagSmoother.KeyTimestampMap;
import gtsam.NonlinearFactorGraph;
import gtsam.Values;

/**
 * Handle vision input using a factor with variable landmarks, instead of the
 * fixed landmarks used in Vision.java.
 * 
 * This approach may be more tolerant of very-wrong tag placement (e.g.
 * hand-held), and should always be able to come up with a solution. It might be
 * useful for "reset" events, where the fixed-landmark approach fails.
 * 
 * It could be better in all respects, so we should try it and see.
 */
public class VisionSLAM {

    static void projection(
            NonlinearFactorGraph newFactors,
            Values newValues,
            KeyTimestampMap newTimestamps) {
                newFactors.add(PlanarProjectionFactor2.newPlanarProjectionFactor2())
    }

}
