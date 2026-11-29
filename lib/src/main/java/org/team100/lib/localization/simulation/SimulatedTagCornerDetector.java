package org.team100.lib.localization.simulation;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;

import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Offset;
import org.team100.lib.coherence.Takt;
import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.geometry.Metrics;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.state.StateSE2;
import org.team100.lib.uncertainty.IsotropicNoiseSE2;
import org.team100.lib.uncertainty.VisionNoise;
import org.team100.lib.util.ArrayUtil;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StructArrayPublisher;

/**
 * Publishes AprilTag BlipWithCorners sightings on Network Tables, just like
 * real
 * cameras would.
 * 
 * This uses a separate client NT instance, so there will be weird delays due to
 * NT rate-limiting -- these are realistic and so should be handled correctly.
 * 
 * TODO: I made the mistake of modeling *error* as *noise* in this class, which
 * is wrong.
 * 
 * The cameras have pretty low noise and pretty high repeatability but also
 * nontrivial error.
 * 
 * So fix that.
 */
public class SimulatedTagCornerDetector {
    private static final boolean DEBUG = false;
    private static final boolean PUBLISH_DEBUG = false;
    // these are the extents of the normalized image coordinates
    // i.e. in WPILib coordinates this would be Y/X and Z/X.
    // our real cameras can see horizontally to about
    // 0.8 on each side. we didn't measure the vertical
    // extent, but it's probably something like 0.6.
    //
    // see
    // https://docs.google.com/spreadsheets/d/1x2_58wyVb5e9HJW8WgakgYcOXgPaJe0yTIHew206M-M
    private static final double HFOV = 0.8;
    private static final double VFOV = 0.6;
    // past about 80 degrees, you can't see the tag.
    private static final double OBLIQUE_LIMIT_RAD = 1.4;
    // past about six meters, the tag appears too small to see.
    private static final double MAX_RANGE_M = 6;
    // try much less range
    // private static final double MAX_RANGE_M = 2;
    // camera frame is from 85 ms ago, more or less
    private static final double MEAN_DELAY = 0.085;
    private static final double STDEV_DELAY = 0.02;

    /**
     * This is an awful hack that scales the "accuracy" from Wang2016 to obtain a
     * "noise" level.
     * TODO: measure the actual (low) noise, and model the accuracy correctly here.
     */
    private static final double NOISE_RATIO = 0.25;

    private final List<Camera> m_cameras;
    private final FieldTagMap m_layout;
    /** Estimate for the given timestamp in seconds */
    private final DoubleFunction<StateSE2> m_history;

    private final Map<Camera, StructArrayPublisher<BlipWithCorners>> m_publishers;
    /** client instance, not the default */
    private final NetworkTableInstance m_inst;
    private final Random m_rand;
    private final CornersFromPose m_corners;

    /**
     * 
     * @param cameras
     * @param layout
     * @param history pose history by timestamp (sec)
     */
    public SimulatedTagCornerDetector(
            List<Camera> cameras,
            FieldTagMap layout,
            DoubleFunction<StateSE2> history) {
        m_cameras = cameras;
        m_layout = layout;
        m_history = history;
        m_publishers = new HashMap<>();
        // Use a separate instance so that the timestamps are written realistically.
        m_inst = NetworkTableInstance.create();
        // This is a client just like the camera is a client.
        m_inst.setServer("localhost");
        m_inst.startClient("SimulatedTagDetector");
        m_rand = new Random();
        // corner noise std dev is one pixel.
        m_corners = new CornersFromPose(m_rand::nextGaussian);
        for (Camera camera : m_cameras) {
            // see tag_detector.py
            // name is "vision/{IDENTITY}/blips_with_corners"
            String name = "vision/" + camera.getSerial() + "/blips_with_corners";
            m_publishers.put(
                    camera,
                    m_inst.getStructArrayTopic(
                            name, BlipWithCorners.struct).publish(PubSubOption.KEEP_DUPLICATES));
        }
    }

    public static SimulatedTagCornerDetector get(
            FieldTagMap layout, DoubleFunction<StateSE2> history) {
        return new SimulatedTagCornerDetector(
                List.of(Camera.SIM0, Camera.SIM1, Camera.SIM2, Camera.SIM3),
                layout,
                history);

    }

    public void run() {
        if (RobotBase.isReal() && !Experiments.INSTANCE.enabled(Experiment.SimulateCameras)) {
            // Real robot, but without simulated cameras.
            return;
        }
        if (DEBUG)
            System.out.println("simulated tag detector");

        // fetch the pose from a little while ago
        double actualDelay = MEAN_DELAY + m_rand.nextGaussian() * STDEV_DELAY;
        double timestampS = Takt.get() - actualDelay;
        Pose2d pose = m_history.apply(timestampS).pose();

        // Use exactly the history lookup timestamp.
        long time = (long) (timestampS * 1000000.0);

        Pose3d robotPose3d = new Pose3d(pose);
        if (DEBUG) {
            System.out.printf("robot pose X %6.2f Y %6.2f Z %6.2f R %6.2f P %6.2f Y %6.2f \n",
                    robotPose3d.getTranslation().getX(), robotPose3d.getTranslation().getY(),
                    robotPose3d.getTranslation().getZ(), robotPose3d.getRotation().getX(),
                    robotPose3d.getRotation().getY(), robotPose3d.getRotation().getZ());
        }
        for (Map.Entry<Camera, StructArrayPublisher<BlipWithCorners>> entry : m_publishers.entrySet()) {
            Camera camera = entry.getKey();
            StructArrayPublisher<BlipWithCorners> publisher = entry.getValue();

            List<BlipWithCorners> blips = new ArrayList<>();
            // z-bore camera pose relative to robot
            Transform3d cameraOffset = Offset.get(camera).offset();
            // z-bore camera pose relative to world
            Pose3d cameraPose3d = robotPose3d.plus(cameraOffset);

            for (FieldTag100 tag : m_layout.all()) {
                if (DEBUG) {
                    System.out.printf("camera %12s ", camera.name());
                }
                // +x out of the page, relative to world
                Pose3d tagPose = tag.getPose();
                if (DEBUG) {
                    System.out.printf("tag id: %2d tag pose: X %6.2f Y %6.2f Z %6.2f R %6.2f P %6.2f Y %6.2f ",
                            tag.getID(), tagPose.getTranslation().getX(), tagPose.getTranslation().getY(),
                            tagPose.getTranslation().getZ(), tagPose.getRotation().getX(), tagPose.getRotation().getY(),
                            tagPose.getRotation().getZ());
                }

                // Transform3d tagInCamera = tagInCamera(
                // () -> m_rand.nextGaussian(), cameraPose3d, tagPose);
                // transform from z-bore-in-world to x-out-of-page-in-world.
                Transform3d tagInCamera = tagInCamera(
                        () -> 0.0, cameraPose3d, tagPose);

                if (visible(tagInCamera)) {
                    // publish it
                    if (DEBUG) {
                        System.out.print("VISIBLE ");
                    }

                    double[] corners = m_corners.corners(camera, tagInCamera);
                    if (corners == null) {
                        // at least one corner is out of view, skip this one.
                        continue;
                    }
                    blips.add(new BlipWithCorners(time, tag.getID(), ArrayUtil.toFloat(corners), tagInCamera));
                } else {
                    // ignore it
                    if (DEBUG) {
                        System.out.print(" . ");
                    }
                }
                if (DEBUG) {
                    System.out.printf("camera: X %6.2f Y %6.2f Z %6.2f R %6.2f P %6.2f Y %6.2f",
                            cameraOffset.getTranslation().getX(), cameraOffset.getTranslation().getY(),
                            cameraOffset.getTranslation().getZ(), cameraOffset.getRotation().getX(),
                            cameraOffset.getRotation().getY(), cameraOffset.getRotation().getZ());
                    Translation3d tagTranslationInCamera = tagInCamera.getTranslation();
                    Rotation3d tagRotationInCamera = tagInCamera.getRotation();
                    System.out.printf(" tag in camera: X %6.2f Y %6.2f Z %6.2f  R %6.2f P %6.2f Y %6.2f\n",
                            tagTranslationInCamera.getX(), tagTranslationInCamera.getY(),
                            tagTranslationInCamera.getZ(), tagRotationInCamera.getX(), tagRotationInCamera.getY(),
                            tagRotationInCamera.getZ());
                }
            }

            publisher.set(
                    blips.toArray(new BlipWithCorners[0]));
            if (PUBLISH_DEBUG) {
                System.out.printf("%s\n", blips);
            }
        }
        m_inst.flush();
    }

    /**
     * Return the transform from the z-bore world-relative camera pose to the
     * x-out-of-the-page world-relative tag pose.
     * 
     * So, e.g. the translation of a tag on bore will have only a z component,
     * and a tag in the "usual" orientation in front of the camera will have a
     * rotation equal to Offset.TAG, which is three rotations, to transform the
     * camera x (towards the right in the camera frame) to the tag x (towards the
     * camera in the camera frame).
     * 
     * @param rand         should supply nextGaussian. Doublesupplier for
     *                     deterministic testing. supply Random.nextGaussian for
     *                     simulation, or 0 for real robot.
     * @param cameraPose3d derived from ground-truth pose estimator, this is the
     *                     true pose of the camera, with +z bore.
     * @param tagPose      canonical tag pose on the field, +x out of the page.
     */
    static Transform3d tagInCamera(
            DoubleSupplier rand, Pose3d cameraPose3d, Pose3d tagPose) {

        // z-bore camera to +x-out-of-page tag.
        Transform3d tagInCamera = new Transform3d(cameraPose3d, tagPose);

        IsotropicNoiseSE2 n = VisionNoise.get(
                tagInCamera.getTranslation().getNorm(),
                Metrics.offAxisAngleRad(tagInCamera));

        Translation3d t = tagInCamera.getTranslation();
        Translation3d tnoise = new Translation3d(
                n.cartesian() * rand.getAsDouble(),
                n.cartesian() * rand.getAsDouble(),
                n.cartesian() * rand.getAsDouble())
                .times(NOISE_RATIO);
        t = t.plus(tnoise);

        Rotation3d r = tagInCamera.getRotation();
        Rotation3d rnoise = new Rotation3d(
                n.rotation() * rand.getAsDouble(),
                n.rotation() * rand.getAsDouble(),
                n.rotation() * rand.getAsDouble())
                .times(NOISE_RATIO);
        r = r.rotateBy(rnoise);
        return new Transform3d(t, r);
    }

    /**
     * If the target is behind the camera, it is never visible.
     */
    static boolean inFront(Transform3d tagInCamera) {
        Translation3d tagTranslationInCamera = tagInCamera.getTranslation();
        double z = tagTranslationInCamera.getZ();
        if (z < 0) {
            if (DEBUG) {
                System.out.printf("   behind (%6.2f) ", z);
            }
            return false;
        }
        if (DEBUG) {
            System.out.printf(" in front (%6.2f) ", z);
        }
        return true;
    }

    /**
     * The tag needs to be facing the camera, at least a little.
     * 
     * We compute the angle between the tag normal vector and the translation
     * vector to find the apparent angle.
     */
    static boolean facing(Transform3d tagInCamera) {
        Translation3d tagTranslationInCamera = tagInCamera.getTranslation();
        Rotation3d tagRotationInCamera = tagInCamera.getRotation();
        // use the "into the page" normal
        Translation3d normal = new Translation3d(-1, 0, 0);
        Translation3d rotatedNormal = normal.rotateBy(tagRotationInCamera);
        Vector<N3> rotatedNormalVector = rotatedNormal.toVector();
        Vector<N3> tagTranslationVector = tagTranslationInCamera.toVector();
        Rotation3d apparentAngle = new Rotation3d(tagTranslationVector, rotatedNormalVector);
        double angle = apparentAngle.getAngle();

        if (Math.abs(angle) > OBLIQUE_LIMIT_RAD) {
            if (DEBUG) {
                System.out.printf(" facing away (%6.2f)", angle);
            }
            return false;
        }
        if (DEBUG) {
            System.out.printf("    angle ok (%6.2f)", angle);
        }
        return true;
    }

    /**
     * The "field of view" is expressed as an angle, but we don't really use an
     * angle, we use the pinhole projection.
     * opencv notation for these normalized coordinates is
     * x'' and y'' so these are x-prime-prime.
     * x is the horizontal dimension, pointing right
     * y is the vertical dimension, pointing down
     * the origin is on the camera bore.
     */
    static boolean inFOV(Transform3d tagInCamera) {
        Translation3d tagTranslationInCamera = tagInCamera.getTranslation();
        double xpp = tagTranslationInCamera.getX() / tagTranslationInCamera.getZ();
        double ypp = tagTranslationInCamera.getY() / tagTranslationInCamera.getZ();
        if (Math.abs(xpp) < HFOV && Math.abs(ypp) < VFOV) {
            if (DEBUG) {
                System.out.printf("  FOV IN xpp %6.2f ypp %6.2f ", xpp, ypp);
            }
            return true;
        }
        if (DEBUG) {
            System.out.printf(" FOV OUT xpp %6.2f ypp %6.2f ", xpp, ypp);
        }
        return false;

    }

    static boolean closeEnough(Transform3d tagInCamera) {
        Translation3d tagTranslationInCamera = tagInCamera.getTranslation();
        double z = tagTranslationInCamera.getZ();
        return (z <= MAX_RANGE_M);
    }

    static boolean visible(Transform3d tagInCamera) {
        if (!closeEnough(tagInCamera)) {
            return false;
        }
        if (!inFront(tagInCamera)) {
            return false;
        }
        if (!facing(tagInCamera)) {
            return false;
        }
        if (!inFOV(tagInCamera)) {
            return false;
        }
        return true;
    }

}
