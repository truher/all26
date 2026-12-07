package org.team100.lib.targeting.network;

import org.team100.lib.network.Synced;
import org.wpilib.math.geometry.Rotation3d;

public class Target implements Synced {
    private final long timestamp;
    // TODO: replace this type with DirectionR3.
    private final Rotation3d sight;
    private final float range;

    /**
     * @param timestamp microseconds
     * @param sight     bearing to target
     * @param range     range to target, meters
     */
    public Target(long timestamp, Rotation3d sight, float range) {
        this.timestamp = timestamp;
        this.sight = sight;
        this.range = range;
    }

    @Override
    public long getTimestamp() {
        return timestamp;
    }

    /**
     * This used to be based on "x-bore" coordinates, but now it uses "z-bore",
     * like the apriltags coordinates, so that we can use the same offset.
     * so a positive y in x-bore would be a negative x in z-bore.
     */
    public Rotation3d sight() {
        return sight;
    }

    public float range() {
        return range;
    }

    public static final TargetStruct struct = new TargetStruct();

}
