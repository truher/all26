package org.team100.lib.network;

/** A payload with a timestamp. See SYNC.md. */
public interface Synced {
    /**
     * Server time in microseconds.
     * 
     * The timestamp of a blip is synchronized using Sync, so it is assumed to be
     * exactly in sync with the real server time; there are no additional offsets.
     */
    long getTimestamp();

}
