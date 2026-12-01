package org.team100.lib.camera;

import java.util.ArrayList;
import java.util.List;

import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.util.StrUtil;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * This represents the Tangram 10x10 target grid.
 * 
 * The tag id determines the location in the grid, modulo 100.
 * 
 * https://docs.tangramvision.com/metrical/targets/target_construction/#small-tag-configuration
 */
public class CalibrationTarget {
    private static final boolean DEBUG = false;
    /** Distance between corners in meters */
    public static double MARKER_LENGTH = 0.0635;
    /** Grid is 10x10 */
    private static int MARKER_GRID_WIDTH = 10;
    /** Space between tags is 25% of the tag length */
    private static double TAG_SPACING = 0.25;
    private static double GRID_SPACING = MARKER_LENGTH * (1 + TAG_SPACING);

    private final List<FieldTag100> m_tags;

    /**
     * @param origin world pose of the zeroth tag, in the lower-left corner; this is
     *               x-out-of-the-page, pointing at the camera (so certainly not
     *               zero).
     * @param page   0 for 0-99, 1 for 100-199, etc.
     */
    public CalibrationTarget(Pose3d origin, int page) {
        m_tags = new ArrayList<>();
        for (int i = page * 100; i < (page + 1) * 100; ++i) {
            m_tags.add(tag(origin, i));
        }
    }

    public Iterable<FieldTag100> all() {
        return m_tags;
    }

    /** the center of the target relative to the origin (lower-left tag) */
    public static Transform3d center() {
        double l = 4.5 * GRID_SPACING;
        return new Transform3d(0, l, l, Rotation3d.ZERO);
    }

    /** Corner landmarks in the YZ plane. */
    public static Translation3d[] landmarks(Pose3d origin, int id) {
        return tag(origin, id).corners();
    }

    private static FieldTag100 tag(Pose3d origin, int id) {
        return new FieldTag100(id, MARKER_LENGTH, center(origin, id));
    }

    /**
     * Center pose of the given tag id, modulo 100. Tag "zero" is at the origin.
     * 
     * In the Tangram image, zero is lower left, one is to the right of that,
     * ten is above zero, etc.
     * 
     * This uses camera coordinates, x-right, y-down, z-forward.
     * 
     * This uses WPI coordinates for tags facing the camera:
     * x towards the camera, y-right, z-up.
     * 
     * The tag orientation is facing the camera, normal out of the page.
     * 
     * @param origin pose of zeroth tag should point out of the page
     * @param id     tag id
     */
    static Pose3d center(Pose3d origin, int id) {
        if (DEBUG)
            System.out.printf("id %d origin %s\n", id, StrUtil.poseStr(origin));
        // Works for all three versions.
        id = id % 100;
        int col = id % MARKER_GRID_WIDTH;
        int row = id / MARKER_GRID_WIDTH;
        double y = col * GRID_SPACING;
        double z = row * GRID_SPACING;
        return origin.plus(new Transform3d(0, y, z, Rotation3d.ZERO));
    }

}
