package org.team100.lib.localization.map;

import org.team100.lib.util.StrUtil;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Like WPILib FieldTag, but with size.
 * 
 * This uses the WPI conventional coordinates. The tag rotation has the x axis
 * pointing "out of the page", and the tag lies in the YZ plane, y-right, z-up.
 * 
 * (This is new for 2027 for Team 100, we used to use "into the page".)
 * 
 * Tag corners wrap around the x axis, lower-left (+y,-z) first , then
 * counter-clockwise.
 */
public class FieldTag100 {
    /**
     * FRC Apriltags are 6.5 inches from corner to corner. The white border extends
     * to 8.125 inches, but 6.5 inches is the visible part.
     * 
     * We sometimes use different sizes (e.g. for calibration).
     */
    public static final double FIELD_TAG_SIZE_M = 0.1651;
    private final int m_id;
    private final double m_size;
    private final Pose3d m_pose;
    private final Translation3d[] m_corners;

    /** Use the default field tag size, 6.5 inches. */
    public FieldTag100(int ID, Pose3d pose) {
        this(ID, FIELD_TAG_SIZE_M, pose);
    }

    public FieldTag100(int ID, double size, Pose3d pose) {
        this(ID, size, pose, makeCorners(size, pose));
    }

    public static Translation3d[] makeCorners(double size, Pose3d pose) {
        double H = size / 2;
        Transform3d LL = new Transform3d(0, -H, -H, Rotation3d.ZERO);
        Transform3d LR = new Transform3d(0, H, -H, Rotation3d.ZERO);
        Transform3d UR = new Transform3d(0, H, H, Rotation3d.ZERO);
        Transform3d UL = new Transform3d(0, -H, H, Rotation3d.ZERO);
        return new Translation3d[] {
                pose.transformBy(LL).getTranslation(),
                pose.transformBy(LR).getTranslation(),
                pose.transformBy(UR).getTranslation(),
                pose.transformBy(UL).getTranslation() };
    }

    /** For testing */
    public FieldTag100(int ID, double size, Pose3d pose, Translation3d[] corners) {
        m_id = ID;
        m_size = size;
        m_pose = pose;
        m_corners = corners;
    }

    /** Tag ID. */
    public int getID() {
        return m_id;
    }

    /** Length of one side, in meters. */
    public double size() {
        return m_size;
    }

    /** Field-relative pose, +x out-of-the-page. */
    public Pose3d getPose() {
        return m_pose;
    }

    /**
     * Tag orientation is +x out-of-the-page, in the YZ plane.
     * 
     * Returns corners: lower-left, lower-right, upper-right, upper-left.
     */
    public Translation3d[] corners() {
        return m_corners;
    }

    @Override
    public String toString() {
        return "tag [" + m_id + "  " + StrUtil.poseStr(m_pose) + "]";
    }

}
