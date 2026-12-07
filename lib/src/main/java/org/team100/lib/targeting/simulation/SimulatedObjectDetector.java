package org.team100.lib.targeting.simulation;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.team100.lib.targeting.network.Target;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;

public class SimulatedObjectDetector {
    private static final boolean DEBUG = false;
    /** horizontal field of view, half-angle */
    private final static double HFOV_HALF = Math.toRadians(40);
    /** vertical field of view, half-angle */
    private final static double VFOV_HALF = Math.toRadians(31.5);

    private SimulatedObjectDetector() {

    }

    /**
     * Gets the bearing to the object in the frame.
     * 
     * @param timeUs       timestamp in microseconds
     * @param robotPose    Pose of the robot
     * @param cameraOffset relative to the robot
     * @param objects      field relative translation of any objects
     */
    public static List<Target> getRotations(
            long timeUs,
            Pose2d robotPose,
            Transform3d cameraOffset,
            Translation2d[] objects) {
        ArrayList<Target> list = new ArrayList<>();
        for (Translation2d object : objects) {
            if (DEBUG) {
                System.out.printf("object %s\n", object);
            }
            getRotInCamera(timeUs, robotPose, cameraOffset, object).ifPresent(list::add);
        }
        return list;
    }

    /**
     * Return the camera-relative rotation for the note, given the robot pose.
     */
    static Optional<Target> getRotInCamera(
            long timeUs,
            Pose2d robotPose,
            Transform3d cameraOffset,
            Translation2d note) {
        Transform3d noteInCameraCoordinates = getNoteInCameraCoordinates(
                robotPose, cameraOffset, note);
        if (DEBUG)
            System.out.printf("noteInCameraCoordinates %s\n", noteInCameraCoordinates);

        // the camera sighting is relative to the camera z axis.
        Vector<N3> zVec = VecBuilder.fill(0, 0, 1);
        Translation3d translation = noteInCameraCoordinates.getTranslation();
        Vector<N3> noteVec = translation.toVector();
        Rotation3d rot = new Rotation3d(zVec, noteVec);
        if (Math.abs(rot.getY()) >= VFOV_HALF
                && Math.abs(rot.getZ()) >= HFOV_HALF) {
            if (DEBUG) {
                System.out.print("out of frame\n");
            }
            return Optional.empty();
        }
        if (DEBUG) {
            System.out.printf("rot %s\n", rot);
        }
        return Optional.of(new Target(timeUs, rot, (float) translation.getNorm()));
    }

    /**
     * Find the note transform relative to the camera, given the field-relative
     * robot pose and note translation
     */
    static Transform3d getNoteInCameraCoordinates(
            Pose2d robotPose, Transform3d cameraOffset, Translation2d note) {
        Pose2d notePose = new Pose2d(note, new Rotation2d());
        Translation2d relative = notePose.relativeTo(robotPose).getTranslation();
        return getNoteInCameraCoordinates(cameraOffset, relative);
    }

    /**
     * Given a translation on the floor relative to the robot, return the transform
     * relative to the camera.
     */
    static Transform3d getNoteInCameraCoordinates(
            Transform3d cameraOffset, Translation2d relative) {
        Transform3d robotToTarget = new Transform3d(
                new Translation3d(relative.getX(), relative.getY(), 0),
                new Rotation3d());
        Transform3d cameraToRobot = cameraOffset.inverse();
        return cameraToRobot.plus(robotToTarget);
    }
}
