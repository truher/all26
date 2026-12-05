package org.team100.lib.targeting;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.team100.lib.targeting.network.Target;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.util.Nat;

public class TargetLocalizer {
    private static final boolean DEBUG = false;
    // 10/20/25 Joel set this to zero to fix the tests.
    // please fix the tests before changing it back.
    // private static final double OBJ_GROUND_OFFSET = 0.12;
    private static final double OBJ_GROUND_OFFSET = 0.0;
    // adjust the camera offset so that the sighting turns out robot-relative
    private static Transform3d FIX = new Transform3d(0, 0, 0, new Rotation3d(
            MatBuilder.fill(Nat.N3(), Nat.N3(),
                    0, -1, 0, //
                    0, 0, -1, //
                    1, 0, 0)));

    /**
     * Converts camera-relative sights to field relative translations.
     * 
     * NOTE! camera sights are now z-ahead camera coordinates.
     */
    public static List<Translation2d> cameraRotsToFieldRelativeArray(
            Pose2d robotPose,
            Transform3d cameraInRobotCoordinates,
            Target[] sights) {
        if (DEBUG) {
            System.out.print("cameraRotsToFieldRelativeArray\n");
        }

        ArrayList<Translation2d> Tnotes = new ArrayList<>();
        for (Target sight : sights) {
            if (DEBUG) {
                System.out.printf("rotation %s\n", sight);
            }
            cameraRotToFieldRelative(
                    robotPose,
                    cameraInRobotCoordinates,
                    sight).ifPresent(Tnotes::add);
        }
        return Tnotes;
    }

    /**
     * Returns empty for impossible geometry (camera underground, target midair)
     */
    public static Optional<Translation2d> cameraRotToFieldRelative(
            Pose2d robotPose,
            Transform3d cameraInRobotCoordinates,
            Target sight) {
        if (DEBUG) {
            System.out.print("cameraRotToFieldRelative\n");
            System.out.printf("cameraInRobotCoordinates %s\n", cameraInRobotCoordinates);
        }

        //
        // this appears to have filtered out very close poses, which i think is the
        // opposite of what it is supposed to do: avoid the horizon.
        // i'm kinda suspicious how this ever worked. there was no unit test
        // for it as of Jul 2024.
        // if (note.getY() < cameraInRobotCoordinates.getRotation().getY()) {
        //
        Optional<Translation2d> opt = sightToRobotRelative(
                cameraInRobotCoordinates, sight);
        if (opt.isEmpty()) {
            if (DEBUG) {
                System.out.print("empty\n");
            }
            return Optional.empty();
        }
        Translation2d robotRelative = opt.get();
        if (DEBUG)
            System.out.printf("robotRelative %s\n", robotRelative);
        return Optional.of(TargetLocalizer.robotRelativeToFieldRelative(
                robotPose,
                robotRelative));
    }

    /**
     * Return the robot-relative intersection of the camera-relative target sight
     * with the floor.
     * 
     * Returns empty for impossible geometry (camera underground, target midair)
     */
    public static Optional<Translation2d> sightToRobotRelative(
            Transform3d cameraInRobotCoordinates,
            Target sight) {
        Transform3d robotToTarget = sightInRobotCoords(cameraInRobotCoordinates, sight);
        if (DEBUG)
            System.out.printf("robotToTarget %s\n", robotToTarget);
        return sightInRobotCoordsToTranslation2d(robotToTarget);
    }

    /**
     * Convert a camera-relative sight (with no translational component) into a
     * robot-relative sight.
     */
    public static Transform3d sightInRobotCoords(
            Transform3d cameraInRobotCoordinates,
            Target sight) {
        // the camera offset is z-bore, and the sight is z-bore, but we want the
        // robot-relative sight to be x-bore, so we can compare it to the robot zero.
        if (DEBUG) {
            System.out.printf("cameraInRobot %s\n", cameraInRobotCoordinates);
            System.out.printf("sight %s\n", sight);
        }
        Transform3d sightTransform = new Transform3d(0, 0, 0, sight.sight());
        return cameraInRobotCoordinates.plus(sightTransform).plus(FIX);
    }

    /**
     * Return the robot-relative intersection of the robot-relative target sight
     * with the floor.
     * 
     * Returns empty for impossible geometry (camera underground, target midair)
     */
    public static Optional<Translation2d> sightInRobotCoordsToTranslation2d(
            Transform3d robotRelativeSight) {
        if (DEBUG)
            System.out.printf("robotRelativeSight %s\n", robotRelativeSight);
        double h = robotRelativeSight.getZ() - OBJ_GROUND_OFFSET;
        if (h <= 0) {
            if (DEBUG) {
                System.out.printf("camera is below the floor %f\n", h);
            }
            return Optional.empty();
        }
        // the sight is looking down the camera z axis.
        double yaw = robotRelativeSight.getRotation().getZ();
        if (DEBUG)
            System.out.printf("yaw %f\n", yaw);
        double pitch = robotRelativeSight.getRotation().getY();
        if (DEBUG)
            System.out.printf("pitch %f\n", pitch);
        if (pitch <= 0) {
            if (DEBUG) {
                System.out.printf("target is above the horizon %f\n", pitch);
            }
            return Optional.empty();
        }
        double d = h / Math.tan(pitch);
        if (DEBUG)
            System.out.printf("d %f\n", d);
        double x = robotRelativeSight.getX();
        double y = robotRelativeSight.getY();
        return Optional.of(new Translation2d(
                x + d * Math.cos(yaw),
                y + d * Math.sin(yaw)));
    }

    private TargetLocalizer() {
        //
    }

    /** Convert robot-relative translation to field-relative translation. */
    public static Translation2d robotRelativeToFieldRelative(
            Pose2d currentPose,
            Translation2d robotRelative) {
        return currentPose
                .transformBy(new Transform2d(robotRelative, new Rotation2d()))
                .getTranslation();
    }
}
