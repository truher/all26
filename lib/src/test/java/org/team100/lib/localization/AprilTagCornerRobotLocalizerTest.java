package org.team100.lib.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.IOException;
import java.util.List;

import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Camera;
import org.team100.lib.localization.fused.AprilTagCornerTranslator;
import org.team100.lib.localization.fused.VisionMeasurement;
import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.TestLoggerFactory;
import org.team100.lib.logging.primitive.TestPrimitiveLogger;
import org.team100.lib.testing.TestUtil;
import org.team100.lib.uncertainty.NoisyPose2d;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;

public class AprilTagCornerRobotLocalizerTest {
    private static final LoggerFactory logger = new TestLoggerFactory(new TestPrimitiveLogger());

    @Test
    void test0() throws IOException {
        FieldTagMap layout = new FieldTagMap("2025-reefscape.json");
        AprilTagCornerTranslator translator = new AprilTagCornerTranslator(
                logger, layout);
        List<VisionMeasurement> measurement = translator.convert(
                Camera.SIM0,
                new BlipWithCorners[] {
                        new BlipWithCorners(0,
                                15,
                                550, 550,
                                500, 600, 600, 600, 600, 500, 500, 500,
                                new Transform3d()) });
        assertEquals(1, measurement.size());
        VisionMeasurement visionMeasurement = measurement.get(0);
        assertEquals(0.0, visionMeasurement.timestamp(), 0.001);
        NoisyPose2d noisyMeasurement = visionMeasurement.noisyMeasurement();
        Pose2d pose = noisyMeasurement.pose();
        // camera tilts up, so the tag is about 1.5m away but the distance on
        // the floor is a bit less.
        TestUtil.verify(new Pose2d(6.941, 1.914, Rotation2d.ZERO), pose, 0.001);
    }
}
