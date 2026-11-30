package org.team100.lib.localization.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.util.List;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Offset;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.state.StateSE2;
import org.team100.lib.testing.TestUtil;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Nat;

public class SimulatedTagCornerDetectorTest {
    private static final boolean DEBUG = false;
    private static final double DELTA = 0.001;

    @BeforeEach
    void init() {
        HAL.initialize();
    }

    @Test
    void testCoords() {
        Pose3d cameraPose = new Pose3d(0, 0, 0, new Rotation3d(
                MatBuilder.fill(Nat.N3(), Nat.N3(), //
                        0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0)));
        if (DEBUG)
            System.out.println(cameraPose.getRotation().toMatrix());
        Pose3d tagPose = new Pose3d(1, 0, 0, new Rotation3d(0, 0, Math.PI));
        Transform3d tagInCamera = new Transform3d(cameraPose, tagPose);
        if (DEBUG)
            System.out.println(tagInCamera);
        // tag is on the camera z axis
        assertEquals(1, tagInCamera.getZ(), 1e-3);
        if (DEBUG)
            System.out.println(tagInCamera.getRotation().toMatrix());
        // this switches to x, and reverses the direction (out of page).
        TestUtil.verify(new Rotation3d(MatBuilder.fill(Nat.N3(), Nat.N3(), //
                0, 1, 0, //
                0, 0, -1, //
                -1, 0, 0)), tagInCamera.getRotation());
        Transform3d inv = tagInCamera.inverse();
        // inverse: camera is on the tag x axis.
        assertEquals(1, inv.getX(), 1e-3);
    }

    @Test
    void testCrash() throws IOException {
        List<Camera> cameras = List.of(Camera.SIM0, Camera.SIM1, Camera.SIM2, Camera.SIM3);
        FieldTagMap layout = new FieldTagMap("2025-reefscape.json");
        StateSE2 state = new StateSE2(new Pose2d(2.6576, 4.0259, Rotation2d.ZERO));
        // right in front of tag 7
        SimulatedTagCornerDetector sim = new SimulatedTagCornerDetector(
                cameras, layout::all, x -> state);
        // just make sure it doesn't crash
        sim.run();
    }

    @Test
    void testProjection1() {
        // camera at origin, bore looking at +x
        Pose3d cameraPose3d = new Pose3d().plus(Offset.FIX);
        // tag in front, x towards camera
        Pose3d tagPose = new Pose3d(1, 0, 0, new Rotation3d(0, 0, Math.PI));
        Transform3d tagInCamera = SimulatedTagCornerDetector.tagInCamera(
                cameraPose3d, new FieldTag100(0, tagPose));
        // tag appears +z away
        assertEquals(0, tagInCamera.getTranslation().getX(), DELTA);
        assertEquals(0, tagInCamera.getTranslation().getY(), DELTA);
        assertEquals(1, tagInCamera.getTranslation().getZ(), DELTA);
        // tag axis is rotated relative to camera axis
        assertEquals(0, tagInCamera.getRotation().getX(), DELTA); // roll
        assertEquals(Math.PI / 2, tagInCamera.getRotation().getY(), DELTA); // pitch
        assertEquals(-Math.PI / 2, tagInCamera.getRotation().getZ(), DELTA); // yaw
    }

    @Test
    void testProjection2() {
        // camera offset in y
        Pose3d cameraPose3d = new Pose3d(0, 1, 0, new Rotation3d()).plus(Offset.FIX);
        // tag in front, x towards camera
        Pose3d tagPose = new Pose3d(1, 0, 0, new Rotation3d(0, 0, Math.PI));
        Transform3d tagInCamera = SimulatedTagCornerDetector.tagInCamera(
                cameraPose3d, new FieldTag100(0, tagPose));
        // camera in world +y yields image +x
        assertEquals(1, tagInCamera.getTranslation().getX(), DELTA);
        assertEquals(0, tagInCamera.getTranslation().getY(), DELTA);
        assertEquals(1, tagInCamera.getTranslation().getZ(), DELTA);
        // tag is rotated relative to camera
        assertEquals(0, tagInCamera.getRotation().getX(), DELTA); // roll
        assertEquals(Math.PI / 2, tagInCamera.getRotation().getY(), DELTA); // pitch
        assertEquals(-Math.PI / 2, tagInCamera.getRotation().getZ(), DELTA); // yaw
    }

    @Test
    void testProjection3() {
        // camera pan left 45
        Pose3d cameraPose3d = new Pose3d(
                0, 0, 0, new Rotation3d(0, 0, Math.PI / 4)).plus(Offset.FIX);
        // tag in front, x towards camera
        Pose3d tagPose = new Pose3d(1, 0, 0, new Rotation3d(0, 0, Math.PI));
        Transform3d tagInCamera = SimulatedTagCornerDetector.tagInCamera(
                cameraPose3d, new FieldTag100(0, tagPose));

        // camera pan left => image +x
        assertEquals(0.707, tagInCamera.getTranslation().getX(), DELTA);
        assertEquals(0, tagInCamera.getTranslation().getY(), DELTA);
        assertEquals(0.707, tagInCamera.getTranslation().getZ(), DELTA);
        // rotation to obtain the tag normal
        assertEquals(-Math.PI / 2, tagInCamera.getRotation().getX(), DELTA); // roll
        assertEquals(Math.PI / 4, tagInCamera.getRotation().getY(), DELTA); // pitch
        assertEquals(Math.PI, tagInCamera.getRotation().getZ(), DELTA); // yaw
    }

    @Test
    void testFrustum() {
        // normalized coordinates here are (1,1), which is outside the FOV.
        assertFalse(SimulatedTagCornerDetector.visible(
                new Transform3d(new Translation3d(1, 1, 1), new Rotation3d(0, 0, Math.PI))));

        // normalized coordinates are (0.5, 0.5) which is visible.
        assertTrue(SimulatedTagCornerDetector.visible(
                new Transform3d(new Translation3d(0.5, 0.5, 1), new Rotation3d(0, 0, Math.PI))));

        // frustum faces forwards only.
        assertFalse(SimulatedTagCornerDetector.visible(
                new Transform3d(new Translation3d(0.5, 0.5, -1), new Rotation3d(0, 0, Math.PI))));
    }

    @Test
    void testFrontBack() {
        // how to tell if the tag is facing us?
        // here's a sample, tag 10 seen from the back
        Transform3d tag10InCamera = new Transform3d(
                new Translation3d(2.20, 0.26, 1.22),
                new Rotation3d(0.04, 0.71, -2.89));
        // what's the angle between the rotation here and 1,0,0 (the camera bore)?
        Rotation3d tag10RotationInCamera = tag10InCamera.getRotation();
        // this is the total rotation, we don't care what the axis of rotation is,
        // if the tag rotates around *any* axis more than pi/2, it's not visible.
        double angle = tag10RotationInCamera.getAngle();
        assertEquals(2.92, angle, DELTA);

        // facing away is invisible
        assertFalse(SimulatedTagCornerDetector.visible(
                new Transform3d(new Translation3d(1, 0, 0), new Rotation3d(0, 0, 1))));
    }

    @Test
    void testVisible1() {
        Rotation3d tag6 = new Rotation3d(0.62, -0.36, -0.93);
        // this case
        // Rotation3d(Quaternion(0.861, 0.191, -0.286, -0.371))
        // from above
        // Rotation3d(Quaternion(-0.862, -0.192, 0.286, 0.369))
        double angle = tag6.getAngle();
        assertEquals(1.063, angle, DELTA);

        // this seems reasonable
        Rotation3d thiscase = new Rotation3d(new Quaternion(0.861, 0.191, -0.286, -0.371));
        assertEquals(1.062, thiscase.getAngle(), DELTA);
        // this seems very wrong
        Rotation3d othercase = new Rotation3d(new Quaternion(-0.862, -0.192, 0.286, 0.369));
        assertEquals(5.224, othercase.getAngle(), DELTA);
    }

    @Test
    void testTag6() throws IOException {
        FieldTagMap layout = new FieldTagMap("2025-reefscape.json");
        // robot is in front of tag 18
        Pose2d robotPose = new Pose2d(2.6576, 4.0259, Rotation2d.ZERO);
        Pose3d robotPose3d = new Pose3d(robotPose);

        // camera on the left front, looking up and to the left.
        Transform3d cameraOffset = Offset.fixed(
                new Transform3d(
                        new Translation3d(0.198, 0.284, 0.811),
                        new Rotation3d(-0.043, -0.705, 0.254).inverse()))
                .offset();

        Pose3d cameraPose3d = robotPose3d.plus(cameraOffset);
        assertEquals(2.855, cameraPose3d.getTranslation().getX(), DELTA);
        assertEquals(4.31, cameraPose3d.getTranslation().getY(), DELTA);
        assertEquals(0.811, cameraPose3d.getTranslation().getZ(), DELTA);
        // note the z-forward orientation
        assertEquals(-2.268, cameraPose3d.getRotation().getX(), DELTA);
        assertEquals(-0.121, cameraPose3d.getRotation().getY(), DELTA);
        assertEquals(-1.765, cameraPose3d.getRotation().getZ(), DELTA);

        // tag 19 is to the left
        Pose3d tagPose = layout.getTagPose(19).get();
        Transform3d tagInCamera = new Transform3d(cameraPose3d, tagPose);

        Translation3d tagTranslationInCamera = tagInCamera.getTranslation();
        Rotation3d tagRotationInCamera = tagInCamera.getRotation();

        // tag is to the left
        assertEquals(-0.718, tagTranslationInCamera.getX(), DELTA);
        // tag is on above
        assertEquals(-0.392, tagTranslationInCamera.getY(), DELTA);
        // tag is about 1m away
        assertEquals(1.121, tagTranslationInCamera.getZ(), DELTA);
        //
        assertEquals(-2.451, tagRotationInCamera.getX(), DELTA);
        //
        assertEquals(0.597, tagRotationInCamera.getY(), DELTA);
        //
        assertEquals(2.701, tagRotationInCamera.getZ(), DELTA);

        Translation3d normal = new Translation3d(-1, 0, 0);
        // this points "out of the page" of the tag
        Translation3d rotatedNormal = normal.rotateBy(tagRotationInCamera);
        Vector<N3> rotatedNormalVector = rotatedNormal.toVector();
        Vector<N3> tagTranslationVector = tagTranslationInCamera.toVector();
        Rotation3d apparentAngle = new Rotation3d(tagTranslationVector, rotatedNormalVector);
        double angle = apparentAngle.getAngle();
        assertEquals(1.403, angle, DELTA);
    }

    @Test
    void testCloseEnough() {
        assertTrue(SimulatedTagCornerDetector.closeEnough(
                new Transform3d(0, 0, 1, Offset.TAG)));
        assertFalse(SimulatedTagCornerDetector.closeEnough(
                new Transform3d(0, 0, 7, Offset.TAG)));
    }

    @Test
    void testInFront() {
        assertTrue(SimulatedTagCornerDetector.inFront(
                new Transform3d(0, 0, 1, Offset.TAG)));
        assertFalse(SimulatedTagCornerDetector.inFront(
                new Transform3d(0, 0, -1, Offset.TAG)));
    }

    @Test
    void testFacing() {
        assertTrue(SimulatedTagCornerDetector.facing(
                new Transform3d(0, 0, 1, Offset.TAG)));
        // this tag is facing exactly away
        assertFalse(SimulatedTagCornerDetector.facing(
                new Transform3d(0, 0, 1, new Rotation3d(
                        MatBuilder.fill(Nat.N3(), Nat.N3(),
                                0, -1, 0, //
                                0, 0, -1, //
                                1, 0, 0)))));
    }

    @Test
    void testInFOV() {
        assertTrue(SimulatedTagCornerDetector.inFOV(
                new Transform3d(0, 0, 1, Offset.TAG)));
        assertFalse(SimulatedTagCornerDetector.inFOV(
                new Transform3d(2, 0, 1, Offset.TAG)));
    }
}
