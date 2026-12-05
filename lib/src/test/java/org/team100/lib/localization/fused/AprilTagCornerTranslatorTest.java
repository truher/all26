package org.team100.lib.localization.fused;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Map;
import java.util.Optional;

import org.junit.jupiter.api.Test;
import org.team100.lib.camera.Camera;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.TestLoggerFactory;
import org.team100.lib.logging.primitive.TestPrimitiveLogger;
import org.team100.lib.testing.TestUtil;
import org.team100.lib.uncertainty.IsotropicNoiseSE2;
import org.team100.lib.uncertainty.NoisyPose2d;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;

public class AprilTagCornerTranslatorTest {
    private static final LoggerFactory log = new TestLoggerFactory(new TestPrimitiveLogger());

    @Test
    void test0() {
        // one tag, one meter from the origin
        FieldTagMap layout = new FieldTagMap(
                Map.of(1,
                        new FieldTag100(1,
                                new Pose3d(1, 0, 0, new Rotation3d(0, 0, Math.PI)))),
                1, 1);

        AprilTagCornerTranslator translator = new AprilTagCornerTranslator(log, layout);
        Optional<FieldTag100> opt = layout.getTag(1);
        assertTrue(opt.isPresent());
        FieldTag100 tag = opt.get();
        // tag 1 is on the red side at the trench, most of the way down, and on
        // the far side from the origin, facing towards us with the normal facing out.
        TestUtil.verify(
                new Pose3d(1, 0, 0, new Rotation3d(0, 0, Math.PI)),
                tag.getPose());
        Camera camera = Camera.AT_X;
        BlipWithCorners[] blips = new BlipWithCorners[] {
                new BlipWithCorners(0, 1, 550, 550, 500, 600, 600, 600, 600, 500, 500, 500, null)
        };
        List<VisionMeasurement> vml = translator.convert(camera, blips);
        assertEquals(1, vml.size());
        VisionMeasurement vm = vml.get(0);
        assertEquals(0, vm.timestamp());
        NoisyPose2d np = vm.noisyMeasurement();
        Pose2d est = np.pose();
        // camera is about 1.5m away, directly in front of the tag,
        // so the camera is -0.5 past the origin
        TestUtil.verify(new Pose2d(-0.544, 0, new Rotation2d()), est);
        IsotropicNoiseSE2 n = np.noise();
        // off-axis angle is zero, so there's a whole lot of uncertainty.
        TestUtil.verify(IsotropicNoiseSE2.fromStdDev(4.646, 3.010), n);
    }
}
