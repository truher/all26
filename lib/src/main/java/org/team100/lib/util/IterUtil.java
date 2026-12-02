package org.team100.lib.util;

import java.util.ArrayList;
import java.util.List;

public class IterUtil {

    /** Return an iterable of a followed by b. */
    public static <T> Iterable<T> concat(Iterable<T> a, Iterable<T> b) {
        List<T> all = new ArrayList<>();
        a.forEach(all::add);
        b.forEach(all::add);
        return all;
    }

}
