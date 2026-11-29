package org.team100.lib.camera;

import java.util.EnumMap;
import java.util.Map;

import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.util.Nat;

/**
 * For fixed cameras, the offset from the robot zero (center of the frame, on
 * the floor, x-forward, z-up) to the camera bore (z-forward, x-right)
 */
public class Offset {
    /**
     * Temporary fix for old offsets which were measured with x down the barrel.
     * 
     * This is two rotations, e.g. roll 90 left, yaw 90 right, so that the camera z
     * is parallel with the world x, and the camera x is pointing to the right.
     * 
     * TODO: redo these offsets in true camera coordinates (z down the barrel).
     */
    public static final Rotation3d FIXR = new Rotation3d(
            MatBuilder.fill(Nat.N3(), Nat.N3(), //
                    0, 0, 1, //
                    -1, 0, 0, //
                    0, -1, 0));
    /**
     * Transform with zero translation and rotation such that the camera z is
     * pointing at world x, and camera x is pointing at world -y
     */
    public static final Transform3d FIX = new Transform3d(0, 0, 0, FIXR);
    /**
     * Rotation of a tag at the origin, facing the camera.
     */
    public static final Rotation3d TAG = new Rotation3d(
            MatBuilder.fill(Nat.N3(), Nat.N3(), //
                    0, 1, 0, //
                    0, 0, -1, //
                    -1, 0, 0));
    public static final Transform3d TAG_TRANSFORM = new Transform3d(0, 0, 0, TAG);
    /**
     * Default is looking along the robot +x axis
     */
    private static final Offset DEFAULT = new Offset(FIX);
    private static final Map<Camera, Offset> offsets;

    static {
        offsets = new EnumMap<>(Camera.class);
        offsets.put(Camera.CAMERA_2A, new Offset(
                fromCalibration(
                        new Transform3d(1, 0, 0.45, new Rotation3d(0, 0, 0)),
                        new Transform3d(0.651, -0.0641, -0.0852, new Rotation3d(0.0715, 0.4975, -0.084)))
                        .plus(FIX)));
        offsets.put(Camera.COLOR_DETECT_1, new Offset(
                fromCalibration(
                        new Transform3d(0.31, -1, 0.26, new Rotation3d(0, 0, -(Math.PI / 2))),
                        new Transform3d(0.795, -0.456, 0.178, new Rotation3d(0.031, 0.342, -0.113)))
                        .plus(FIX)));

        ///////
        //
        // For unit tests.
        //
        offsets.put(Camera.TEST4, new Offset(
                new Transform3d(
                        new Translation3d(0, 0, 1),
                        new Rotation3d(0, 0, 0)).plus(FIX)));
        offsets.put(Camera.TEST5, new Offset(
                new Transform3d(
                        new Translation3d(0, 0.1, 1),
                        new Rotation3d(0, 0, 0)).plus(FIX)));

        ///////
        //
        // For simulated tag detector cameras.
        // These point in the cardinal directions.
        // New: tilting up a bit, closer to the floor.
        //
        offsets.put(Camera.SIM0, new Offset(
                new Transform3d(
                        new Translation3d(0, 0, 0.25),
                        new Rotation3d(0, -0.5, 0)).plus(FIX)));
        offsets.put(Camera.SIM1, new Offset(
                new Transform3d(
                        new Translation3d(0, 0, 0.25),
                        new Rotation3d(0, -0.5, Math.PI / 2)).plus(FIX)));
        offsets.put(Camera.SIM2, new Offset(
                new Transform3d(
                        new Translation3d(0, 0, 0.25),
                        new Rotation3d(0, -0.5, Math.PI)).plus(FIX)));
        offsets.put(Camera.SIM3, new Offset(
                new Transform3d(
                        new Translation3d(0, 0, 0.25),
                        new Rotation3d(0, -0.5, -Math.PI / 2)).plus(FIX)));
        offsets.put(Camera.AT_X, new Offset(
                new Transform3d().plus(FIX)));
        offsets.put(Camera.UNKNOWN,
                new Offset(new Transform3d()));
    }

    public static Offset get(Camera camera) {
        Offset o = offsets.get(camera);
        if (o == null) {
            System.out.printf("Unknown offset for camera %s\n", camera);
            return DEFAULT;
        }
        return o;
    }

    /**
     * This is now the "true" camera offset, such that the camera coordinates are
     * correct (z down the bore, x to the right, y down). This choice of coordinates
     * means that "trivial" offsets (camera looking along robot +x) will not
     * actually be trivial.
     */
    private final Transform3d offset;

    private Offset(Transform3d offset) {
        this.offset = offset;
    }

    public static Offset fixed(Transform3d offset) {
        return new Offset(offset.plus(FIX));
    }

    /**
     * Transform from the robot to the camera. For a camera pointing straight ahead,
     * which is the x axis of the robot, the transform will be two 90 degree
     * rotations, to get the bore of the camera (on z) to be pointing ahead.
     */
    public Transform3d offset() {
        return offset;
    }

    /**
     * Use this to calibrate the cameras. Set the transform to identity, set a tag
     * in a known location ("robot to tag"), and enter what the camera thinks the
     * tag pose is -- this appears on glass as "camera to tag".
     */
    static Transform3d fromCalibration(Transform3d robotToTag, Transform3d cameraToTag) {
        return robotToTag.plus(cameraToTag.inverse());
    }
}
