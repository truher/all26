package org.team100.frc2026.field;

import java.util.Optional;
import java.util.OptionalDouble;

import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.shape.Rectangle2d;

/**
 * These measurements are from Onshape.
 * 
 * https://cad.onshape.com/documents/8a691e28680da30504859fce/w/c6aa636fb23edb3f1e272fb1/e/c043973ea96914e2eaa1e8fc
 */
public class FieldConstants2026 {
    private static final boolean DEBUG = false;
    /** Field width in meters */
    private static final double FIELD_WIDTH = 8.069;
    private static final double FIELD_LENGTH = 16.541;
    /**
     * Center of the hub target, inside the cone.
     * 
     * Use this for aiming.
     * 
     * Height is the bottom of the cone.
     */
    public static final Translation3d BLUE_HUB = new Translation3d(
            4.626, 4.035, 1.434);
    public static final Translation3d RED_HUB = new Translation3d(
            FIELD_LENGTH - 4.626, FIELD_WIDTH - 4.035, 1.434);
    /**
     * Estimate of the inclination of the hub funnel from horizontal.
     * We want shots to come in from at least this high.
     */
    public static final double HUB_ELEVATION = 1.0;
    /**
     * The rectangular base of the hub.
     * 
     * Avoid hitting this when lobbing.
     */
    public static final Rectangle2d HUB_BASE = new Rectangle2d(
            new Translation2d(4.028, 3.438),
            new Translation2d(5.223, 4.631));

    /**
     * Area on the field where you're allowed to shoot.
     * 
     * Measured from the outside edge of the tape to the wall.
     * 
     * Does not include the bump.
     * 
     * G407: bumpers must overlap this zone, or major foul (15 pt).
     */
    public static final Rectangle2d BLUE_ZONE = new Rectangle2d(
            new Translation2d(0.000, 0.000),
            new Translation2d(4.029, FIELD_WIDTH));
    public static final Rectangle2d RED_ZONE = new Rectangle2d(
            new Translation2d(12.512, 0.000),
            new Translation2d(FIELD_LENGTH, FIELD_WIDTH));
    /**
     * Middle zone of the field.
     * 
     * Measured between the faces of each hub.
     * 
     * Does not include the bump.
     */
    public static final Rectangle2d NEUTRAL_ZONE = new Rectangle2d(
            new Translation2d(5.223, 0.000),
            new Translation2d(11.318, FIELD_WIDTH));

    /**
     * Target depends on robot location.
     * 
     * In our own zone: shoot to score.
     * In the neutral zone: lob to our zone.
     * Otherwise: empty.
     */
    public static Optional<Translation2d> TARGET(Optional<Alliance> alliance, Translation2d robotPosition) {
        if (alliance.isEmpty() || alliance.get() == Alliance.BLUE) {
            if (FieldConstants2026.BLUE_ZONE.contains(robotPosition))
                return Optional.of(FieldConstants2026.BLUE_HUB.toTranslation2d());
            // always lob from everywhere else
            return Optional.of(new Translation2d(2, robotPosition.getY()));
        } else {
            if (FieldConstants2026.RED_ZONE.contains(robotPosition))
                return Optional.of(FieldConstants2026.RED_HUB.toTranslation2d());
            // always lob from everywhere else
            return Optional.of(new Translation2d(FIELD_LENGTH - 2, robotPosition.getY()));

        }
    }

    public static boolean isInAllianceZone(Optional<Alliance> alliance, Translation2d robotPosition) {
        if (alliance.isEmpty() || alliance.get() == Alliance.BLUE)
            return FieldConstants2026.BLUE_ZONE.contains(robotPosition);
        return FieldConstants2026.RED_ZONE.contains(robotPosition);
    }

    public static boolean isInNeutralZone(Translation2d robotPosition) {
        return FieldConstants2026.NEUTRAL_ZONE.contains(robotPosition);
    }

    /**
     * Range to target, meters.
     * 
     * Target depends on location (see above).
     */
    public static OptionalDouble RANGE(Optional<Alliance> alliance, Translation2d robotPosition) {
        Optional<Translation2d> o = TARGET(alliance, robotPosition);
        if (o.isEmpty()) {
            if (DEBUG)
                System.out.println("no target in range");
            return OptionalDouble.empty();
        }
        Translation2d targetPosition = o.get();
        return OptionalDouble.of(robotPosition.getDistance(targetPosition));
    }

    /** 2d distance to the hub center, for scoring. */
    public static double rangeToHub(Optional<Alliance> alliance, Translation2d robotPosition) {
        if (alliance.isEmpty() || alliance.get() == Alliance.BLUE)
            return robotPosition.getDistance(FieldConstants2026.BLUE_HUB.toTranslation2d());
        return robotPosition.getDistance(FieldConstants2026.RED_HUB.toTranslation2d());
    }

    /** Distance to the middle of our zone, for lobbing. */
    public static double rangeToLob(Translation2d robotPosition) {
        return robotPosition.getX() - 2;
    }

}
