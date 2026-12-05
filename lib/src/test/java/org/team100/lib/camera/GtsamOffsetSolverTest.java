package org.team100.lib.camera;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.Arrays;
import java.util.List;

import org.junit.jupiter.api.Test;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.network.BlipWithCorners;
import org.team100.lib.testing.TestUtil;
import org.team100.lib.uncertainty.NoisyTransform3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

public class GtsamOffsetSolverTest {
    private static final boolean DEBUG = false;

    @Test
    void test0() {
        GtsamOffsetSolver solver = new GtsamOffsetSolver(FieldTag100.FIELD_TAG_SIZE_M);
        // cx = cy = 550.
        Camera camera = Camera.SIM0;
        List<BlipWithCorners> blips = List.of(
                new BlipWithCorners(0, 0, 550, 550, 500, 600, 600, 600, 600, 500, 500, 500, null));
        GtsamOffsetSolver.Result rr = solver.solve(camera, blips);
        assertEquals(4, rr.n());
        assertEquals(5e-6, rr.rmse(), 1e-6);
        assertEquals(5e-6, rr.mae(), 1e-6);
        assertEquals(5e-6, rr.p95(), 1e-6);
        NoisyTransform3d estimate = rr.result();
        Transform3d t = estimate.transform();
        Translation3d tt = t.getTranslation();
        Rotation3d r = t.getRotation();
        Quaternion q = r.getQuaternion();
        if (DEBUG) {
            System.out.printf("T(%6.3f %6.3f %6.3f) R(%6.3f %6.3f %6.3f)\n",
                    t.getX(), t.getY(), t.getZ(),
                    r.getX(), r.getY(), r.getZ());
            System.out.println(Arrays.toString(estimate.sigma()));
            System.out.printf("Q(%6.3f %6.3f %6.3f %6.3f)",
                    q.getW(), q.getX(), q.getY(), q.getZ());
        }
        // tag is fixed at the origin, camera is -1.5 away in x.
        // thus, tag is 1.5m in front of the camera
        TestUtil.verify(new Translation3d(0, 0, 1.544), tt);
        // tag is in the YZ plane, camera is in the XY plane,
        // for the camera to look at it, roll 90 CCW, then yaw 90 right.
        // to move the tag so the camera can see it, invert the rotation,
        // e.g. pitch 90 up, yaw 90 left
        TestUtil.verify(new Rotation3d(0, -Math.PI / 2, Math.PI / 2), r);
    }

}
