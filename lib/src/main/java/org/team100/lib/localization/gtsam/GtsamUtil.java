package org.team100.lib.localization.gtsam;

import gtsam.Key;
import gtsam.KeyVector;
import gtsam.Pose2;
import gtsam.Symbol;
import gtsam.Values;

public class GtsamUtil {

    /**
     * Remove values from a that are in b. Prevents the solver from complaining on
     * update.
     */
    static void dedupe(Values a, Values b) {
        KeyVector aKeys = a.keys();
        for (int i = 0; i < aKeys.size(); ++i) {
            Key aKey = aKeys.at(i);
            if (b.exists(aKey))
                a.erase(aKey);
        }
    }

    /** Returns most-recent key of type c, or null if none exists. */
    static Key lastKey(Values m_result, char c) {
        // TODO: is it slow to do this every time, cache or keep a lookaside.
        KeyVector allkeys = m_result.keys();
        double maxTime = -Double.MAX_VALUE;
        Key maxKey = null;
        for (int i = 0; i < allkeys.size(); ++i) {
            Key key = allkeys.at(i);
            Symbol symbol = new Symbol(key);
            double timestamp = Keys.sec(symbol);
            if (symbol.chr() == c) {
                if (timestamp > maxTime) {
                    maxTime = timestamp;
                    maxKey = key;
                }
            }
        }
        return maxKey;
    }

    /**
     * Return most-recent key of type c strictly less than k, or null if none
     * exists.
     */
    static Key lowerKey(Values m_result, char c, Key k) {
        // TODO: is it slow to do this every time, cache or keep a lookaside.
        KeyVector allkeys = m_result.keys();
        double maxTime = -Double.MAX_VALUE;
        Key maxKey = null;
        for (int i = 0; i < allkeys.size(); ++i) {
            Key key = allkeys.at(i);
            Symbol symbol = new Symbol(key);
            double timestamp = Keys.sec(symbol);
            if (key.j >= k.j)
                continue;
            if (symbol.chr() == c) {
                if (timestamp > maxTime) {
                    maxTime = timestamp;
                    maxKey = key;
                }
            }
        }
        return maxKey;
    }

    static Pose2 lastPose(Values m_result) {
        Key x = lastKey(m_result, 'x');
        if (x == null)
            return new Pose2();
        return m_result.atPose2(x);
    }

    static double lastBias(Values m_result) {
        Key x = lastKey(m_result, 'b');
        if (x == null)
            return 0;
        return m_result.atDouble(x);
    }
}
