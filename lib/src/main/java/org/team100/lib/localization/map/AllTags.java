package org.team100.lib.localization.map;

import org.team100.lib.camera.CalibrationTarget;

public class AllTags {
    /**
     * Return tag size in meters, based on its id.
     * 
     * Tag ids from 1 to 99 are for localization, the standard FRC size.
     * Tag ids 99 are used for calibration, and are smaller.
     */
    public static double SIZE_FOR_ID(int id) {
        if (id < 100)
            return FieldTag100.FIELD_TAG_SIZE_M;
        return CalibrationTarget.MARKER_LENGTH;
    }

}
