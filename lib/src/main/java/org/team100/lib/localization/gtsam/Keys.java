package org.team100.lib.localization.gtsam;

import gtsam.Key;
import gtsam.Symbol;

/**
 * All keys are compound:
 * 
 * * type, 1 byte, letter
 * * time, any length, microseconds
 * * tag id, 2 bytes
 * * corner id, 1 byte
 */
public class Keys {
    /** Microsecond resolution */
    static Key poseKey(double timestampSec) {
        return poseKey((long) (timestampSec * 1e6));
    }

    /** The timestamp is offset three digits to the left */
    static Key poseKey(long timestampUs) {
        return Key.X(timestampUs * 1000l);
    }

    /** Microsecond resolution */
    static Key biasKey(double timestampSec) {
        return biasKey((long) (timestampSec * 1e6));
    }

    /** The timestamp is offset three digits to the left */
    static Key biasKey(long timestampUs) {
        return Key.B(timestampUs);
    }

    /** Pose of the tag center, +x normal out-of-the-page. */
    static Key tagKey(long timestampUs, int tagid) {
        if (tagid > 99)
            throw new IllegalArgumentException();
        return Key.T(timestampUs * 1000l + tagid * 10l);
    }

    static Key tagKey(double timestampSec, int tagid) {
        return tagKey((long) (timestampSec * 1e6), tagid);
    }

    /** Point at the tag corner. */
    static Key cornerKey(long timestampUs, int tagid, int corner) {
        if (tagid > 99)
            throw new IllegalArgumentException();
        if (corner > 9)
            throw new IllegalArgumentException();
        return Key.C(timestampUs * 1000l + tagid * 10l + corner);
    }

    static Key cornerKey(double timestampSec, int tagid, int corner) {
        return cornerKey((long) (timestampSec * 1e6), tagid, corner);
    }

    /** Seconds */
    static double sec(Symbol symbol) {
        long timestampUs = us(symbol);
        return (double) timestampUs / 1e6;
    }

    /** Microseconds */
    static long us(Symbol symbol) {
        long index = symbol.index();
        long timestampUs = index / 1000;
        return timestampUs;
    }

}
